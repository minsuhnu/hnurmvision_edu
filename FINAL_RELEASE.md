# FINAL RELEASE — hnurmvision_edu（2026-12-05 冻结版）

本文件标记 RoboMaster 自瞄课程项目的最终交付版本。**代码、配置、模型权重已冻结。**

## 版本信息

| 项 | 值 |
|---|---|
| 冻结日期 | 2026-12-05（Asia/Shanghai） |
| 当前基线提交 | `523ab39`（dps: motion-bank fixes + rotation aim guard，基于 `a03e830`/final-20261203） |
| 最终标签 | `final-20261205`（另有 `dps-optim-20261205`） |
| 最终分支 | `final-20261203-full` |
| 训练二进制 | `build/training` SHA-256 `6948a1012253c698576bb411547c31de9e3119728c256e8deb761ddc72b6bedf`（本地构建产物，不入库） |
| 跟踪配置 | `configs/lesson05_tracking.yaml` SHA-256 `2da060a9…`（validation_horizon_ms=260、mesh 10 iter、coast_static 100 ms） |
| 仿真配置 | `configs/simulation.yaml` SHA-256 `5f206289…`（未改动） |
| 仿真器 | `simulation/simulator/bin/daedalus` = `target/release/daedalus` SHA-256 `5741cf3f…`（含 2026-11-27 命中判定修复） |
| 模型权重 | `models/armor_pose_final_v3_best.pt` SHA-256 `3c2f98e4…`（未改动）；mixed_v1 作为真实域回退 |

## 本版相对 final-20261203（a03e830）的改动

| 文件 | 改动 |
|---|---|
| `src/motion_predictor.cpp` / `include/motion_predictor.hpp` | 样本抽稀改为**按模型窗内**（短窗保留逐帧密度）；二次/正弦遇 >0.6 m 大跳变时只拟合最近连续段；正弦角频率细搜索 ±0.08 |
| `src/lesson04_runtime.cpp` | 新增 `RM_MOTION_VALID_HORIZON_MS` 覆盖；记录最近一次“目标在平移”时刻；旋转模型**瞄准/锁存**新增平移旁路 `RM_ROT_AIM_MOTION_GUARD`（默认开） |
| `include/tracking_state.hpp` | 新增 `last_translation_motion_t` |
| `configs/lesson05_tracking.yaml` | `validation_horizon_ms: 200 → 260` |
| 文档/证据 | `20261205_DPS优化实验记录.md`、`submission/optimization_20261205/` |

修复的确定性损失：
1. 全局抽稀让 0.1 s 匀速窗只剩 2–3 点 → Linear 基线长期不可用（仅 6–21% 帧），
   “高阶模型必须优于匀速 20%”的保守门失效；修复后 Linear 可用率 97–98%。
2. 一次鬼影跳变令正弦/二次模型整窗否决 2.6 s；修复后只丢跳变前样本，正弦占比 48–66% → 84–96%。
3. 平移靶伪旋转：鬼影法线骗过 normal-span 门 → 450 ms latch → 瞄准偏 0.3–0.76 m、4–7 发全丢；新增瞄准/锁存旁路后，真旋转靶不受影响（motion=NONE 100%）。

## 配对 A/B（experiments/ab_eval.py，20 s × 2 attempts/round）

| 项 | base best / mean | cand best / mean | Δbest / Δmean | 判定 |
|---|---:|---:|---:|---|
| 平移（2 rounds） | 87.42 / 85.94 | **91.38 / 88.80** | **+3.97 / +2.86** | PASS |
| 旋转（2 rounds） | 90.40 / 88.66 | 89.40 / 89.28 | −1.00 / +0.62 | PASS |
| 近静止（2 rounds） | 91.46 / 91.28 | 91.47 / 91.28 | 0.00 / 0.00 | PASS |
| 远静止（3 rounds） | 92.38 / 90.60 | 91.39 / 89.65 | −0.99 / −0.94 | PASS（guard band 内，双方命中率 100%） |

平移命中率 95.4% → 97.5%；旋转 motion=NONE 100%、rotation_used 98.5% 不变。

## 最终全模型验证（采纳版，每项 2 attempts best-of-2）

| 项（权重） | 会话 A | 会话 B | B 线（Hybrid 参考） |
|---|---:|---:|---:|
| 近静止（20） | 92.39 | 91.39 | 91.95 |
| 远静止（20） | 91.89 | 91.39 | 91.39 |
| 平移（25） | 87.48 | 90.90 | 89.41 |
| 旋转（35） | 88.40 | 89.91 | 86.90 |
| **加权原始 DPS** | **89.66** | **90.75** | **89.44** |

跨会话最好组合加权 **91.05**；仿真器绝对上限约 92.4 DPS（186 发/20.13 s × 10 伤害）。

## 构建与运行

```bash
# 依赖：ROS 2 Humble、CMake/OpenCV/Eigen/yaml-cpp（Hybrid 另需 CUDA/torch/ultralytics）
cd <repo>
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
cmake --build build -j2 --target training
bash scripts/run_realtime.sh --mode opencv --fire
```

## 回退

- 代码/配置：`git checkout pre-dps-optim-20261205 -- <files>`（或用 `final-20261203` 标签整版回退）。
- 运行期开关：`RM_MOTION_PER_WINDOW_THIN=0`、`RM_MOTION_SEGMENT_FIT=0`、
  `RM_ROT_AIM_MOTION_GUARD=0`、`RM_MOTION_VALID_HORIZON_MS=200`。
- 上一版冻结二进制：`a29f8919…`（备份于本地 `/tmp/rm_work/training_baseline_a29f8919`）。

## 已知限制（与 12-03 相同项不重复）

1. 远静止 6 m 存在检测抽签弱会话（历史极差 ~17 DPS，命中率仍 100%）。
2. 平移/旋转单会话方差仍较大（平移 85.9–90.9、旋转 86.9–89.9）；官方两次取高可缓解。
3. 平移/旋转剩余空间主要来自鬼影重捕（硬门控未做）与开火指令平滑（未做），见实验记录 §7。
4. Hybrid 线同步 NN 兜底导致旋转少打 4–8 发，35% 权重下不推荐作为计分线；且依赖 CUDA/权重。
5. 45 ms lead bias、32 mm 竖直偏置、mesh 10 iter 均在本机/本仿真器标定，换环境需重标。
