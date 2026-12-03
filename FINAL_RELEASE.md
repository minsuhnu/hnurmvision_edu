# FINAL RELEASE — hnurmvision_edu（2026-12-03 冻结版）

本文件标记 RoboMaster 自瞄课程项目的最终交付版本。**代码、配置、模型权重已冻结；后续不再改动。**

## 版本信息

| 项 | 值 |
|---|---|
| 冻结日期 | 2026-12-03（Asia/Shanghai） |
| 基线提交 | `54560eb`（sprint-20261201） |
| 最终标签 | `final-20261203` |
| 最终分支 | `final-20261203` |
| 训练二进制 | `build/training` SHA-256 `a29f8919c442f1b066551bcd7b99fe69873a418d0c13d766cb8ca34f333714bc`（本地构建产物，不入库） |
| 跟踪配置 | `configs/lesson05_tracking.yaml` SHA-256 `d836831e…`（mesh_refine_max_iterations=10，coast_static_ms=100） |
| 仿真配置 | `configs/simulation.yaml` SHA-256 `5f206289…` |
| 仿真器 | `simulation/simulator/target/release/daedalus` SHA-256 `5741cf3f…`（含 2026-11-27 命中判定修复） |

## 本版相对 Round24 冻结版（`round24-frozen-v1`）的唯一改动

- 文件：`src/lesson04_runtime.cpp`
- 内容：**旋转关联失败保持**——当整车旋转模型有效且物理合理（|ω|≥1.2、中心距 2.0–5.6 m、samples≥20、运动类型非正弦/二次）且距上次观测 ≤0.40 s 时，锁定跟踪的关联失败不再 `lose()`，改用旋转模型 coast 继续输出控制/开火。
- 开关：默认开启；运行时 `RM_ROT_ASSOC_KEEP=0` 回退旧行为。
- 附带：新增 `RM_ROT_COAST_MS` 环境变量（默认 0 = 使用 YAML 的 120 ms，仅用于实验）。
- 补丁文件：`20261202_rot_assoc_keep.patch`
- 回退：`git checkout round24-frozen-v1 -- src/lesson04_runtime.cpp` 后重新构建（或运行时设 `RM_ROT_ASSOC_KEEP=0`）。

## 答辩/学习文档（2026-12-04 更新）

- deliverables/RoboMaster自瞄系统全解析_答辩文档.docx / .pdf：**13 章、93 页**（新增“最终版导读”与第 13 章：最终版本/补丁/最终四项/DPS 上限/答辩改口清单），目录页码已重排。
- deliverables/RoboMaster自瞄系统交互学习手册.html：新增第 12 节“最终冻结版（2026-12-04）”，侧栏/页脚数据口径全部更新。
- deliverables/项目全解析_最终版导读.md：5 分钟速览版。
- 所有文档以卷首导读与第 13 章为最终口径；第 1–12 章保留 12-03 前教学与分析。

## 验证结果

**最终四项复验（2026-12-03 23:23–23:35，2 attempts × 20 s，best-of-2，无录屏）**

| 项（权重） | A best | A 命中/发射 | B best | B 命中/发射 |
|---|---:|---:|---:|---:|
| 近静止（20） | 90.96 | 183/183 | 90.89 | 183/183 |
| 远静止（20） | 91.46 | 184/184 | 92.39 | 186/186 |
| 平移（25） | 84.93 | 171/181 | 87.41 | 176/182 |
| 旋转（35） | 89.40 | 180/180 | 86.43 | 174/176 |
| **加权原始 DPS** | **88.01** | | **88.76** | |

> 单会话数据；A 平移抽到弱会话（84.9），demo 同二进制为 88.76；历史最好会话 A ≈90.4。完整区间见 20261203_最终考核分析报告.md。

**旋转补丁配对 A/B（2 rounds × 2 attempts）**

| 项 | 模型 A（OpenCV） | 模型 B（Hybrid/final_v3） |
|---|---:|---:|
| 旋转 A/B（2 rounds × 2 attempts） | best 85.93→**89.41**，mean 84.07→**89.03（+4.97）** | best 83.94→**85.49**，mean 83.19→**85.21（+2.02）** |
| 旋转命中率 / 控制占空 | 99.1%→**99.9%** / 92.1%→**98.3%** | — |
| 非旋转项 | 结构性不变（补丁仅在旋转模型有效时触发） | 同左 |

最终四项复验、完整 A/B 证据与上限分析见：
- `20261203_最终考核分析报告.md`
- `20261203_DPS优化终局结论.md`
- `submission/optimization_20261203/`
- `submission/final_release_20261203/`

## 构建与运行

```bash
# 依赖：ROS 2 Humble、CMake/OpenCV/Eigen/yaml-cpp、CUDA（仅 Hybrid 线）
cd <repo>
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash   # 若未编译先运行 scripts/build_training.sh
cmake --build build -j2 --target training

# 模型 A（正式计分推荐线）
bash scripts/run_realtime.sh --mode opencv --fire

# 模型 B（Hybrid：OpenCV + YOLO-pose，权重 models/armor_pose_final_v3_best.pt）
RM_POSE_WEIGHTS=$PWD/models/armor_pose_final_v3_best.pt   bash scripts/run_realtime.sh --mode hybrid --fire --device cuda

# 官方四项复跑（2×20 s best-of-2）
python3 experiments/ab_eval.py --help
```

## 已知限制（写明，避免误解）

1. 仿真器射频 10 Hz × 单发 10 伤害 → 每项 DPS 实际上限 ≈91.4–91.9；本版四项加权最好会话约 **90.4**（绝对上限 91.7 的 ~98.6%）。**100 DPS 在官方规则内不可达。**
2. 检测能力包线约 3–6 m；实测 7 m/8 m 静止靶 = 0 发。
3. Hybrid 线依赖 CUDA/torch/ultralytics 与权重；现场需显式 `--weights`。
4. 所有结论基于本机仿真器 `5741cf3f` + 教学计分参数；换环境需重测。
