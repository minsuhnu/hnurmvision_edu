# 跃鹿战队算法组二阶段培训与考核

> **2026-12-01 Sprint 候选版（未覆盖 round24-frozen-v1）**：
> 网格精修迭代 20→10（processing p50 17→10–11 ms）+ 旋转控制长尾三项修复（Lost ROI 恢复 /
> 模型速度旁路 / 深度重捕守卫，均带物理包线与运动类型守卫）。两轮完整四项配对 A/B：
> opencv 原始加权 86.29→**88.59**（mean 83.10→87.04），hybrid 83.93→**88.90**（mean 81.37→86.29），
> 四项均无结构性下降。详见 [Sprint 改进报告](docs/sprint_20261201_improvement_report.md) 与
> 证据包 [submission/sprint_20261201](submission/sprint_20261201/README.md)。
> 回退：\`round24-frozen-v1\` 标签 + 原 tracking yaml，或 \`RM_ROI_LOST=0 RM_ROT_VEL_BYPASS=0 RM_ROT_DEPTH_REACQ=0\`。

双线考核补测、启动方式和光照干扰结果见[双线考核复核](docs/dual_line_assessment.md)。
逐条验收、缺陷状态和本轮复验证据见[第二阶段双线验收清单](docs/course_acceptance_checklist.md)。
各周提交、考核证据和历史归档的入口见[本地材料索引](submission/README.md)。

## 模型冻结与下载（Round 24 · 2026-11-30）

两个模型已冻结为 `round24-dual-model` 分支 + `round24-frozen-v1` 标签，权重与模型卡见此仓库
[`models/`](models/README.md) 目录（也可在 GitHub Releases 页直接下载）。

- **模型1（OpenCV 传统视觉线）**：纯 C++ 算法，无权重；冻结代码即冻结模型，正式计分推荐。
- **模型2（Hybrid 神经网络线）**：`models/armor_pose_final_v3_best.pt`（SHA-256 `3c2f98e4…`，仿真考核域主交付）
  与 `models/armor_pose_final_v3_640.onnx`（`272a81d2…`）；真实域安全回退 `armor_pose_mixed_v1_*`。

下载与复现步骤、网络契约、指标与开关见 [models/README.md](models/README.md)。
## Round 24 双模型全面升级（2026-11-30）

按"不降低任何一项 DPS"的约束，对两条检测线同时做了算法与工程升级；所有结论都来自同二进制配对
A/B（2 attempts × 20 s、全局 flock），负结果保留开关与记录。详见
[Round 24 升级报告](docs/round24_upgrade_report.md) · [旋转实验报告](docs/rot_lab_report.md) ·
[检测实验报告](docs/det_lab_report.md) · [NN 实验报告](docs/nn_lab_report.md) · 证据包
`submission/round24_20261130/`。

**模型1（OpenCV 线）**：① 旋转提前量锚定修正（旧实现把 image_age 计了两次）+ 25 ms 标定，
冲击级板心切向偏差 −1.46 cm→+0.25 cm；② 四槽位多锚点关联（换板不再触发重捕，控制占空 +0.7 pt）；
③ 旋转估计鲁棒越界剔除（window_valid 88.4%→94.0%，闭环旋转 Δbest +4.03 / Δmean +2.62）；
④ **旋转专属全局最优配对**（最大权匹配 + 运行时 hint，静止/平移帧零行为变化）：
cand best/mean 73.05/71.04、命中率 94.08% → **79.40/77.84、命中率 99.68%**，
Δbest **+6.34** / Δmean **+6.80**（两轮一致）；⑤ 预览检测复用。

**模型2（Hybrid/NN 线）**：① 网络在仿真域从"完全不可用"（recall 2.51%）重训到
**训练场景全帧 rotation recall 99.1%、角点 1.5–1.8 px、opencv 丢检帧子集 97.0%**
（真实域 val 由 mixed_v1 保持 0.780，final_v3 仿真专精 0.725）；② 新增全帧 NN 兜底
（`src/nn_proposal.cpp`）只在"几何检测为空且已有跟踪"时接入控制链路，hybrid 旋转闭环
Δbest +3.47 / Δmean +1.12（非劣），opencv 线零行为变化；③ hybrid yaml 对齐已验证参数，
平移 mean +5.21、best +7.44。


**最终四项矩阵（2026-11-30，同协议 2×20 s best-of-2，修复后仿真器）**

| 项（权重） | 基线 opencv | Round24 opencv | 基线 hybrid | Round24 hybrid |
|---|---:|---:|---:|---:|
| 近静止 3 m（20） | 90.90 | 90.39 | 90.47 | 90.89 |
| 远静止 6 m（20） | 89.90 | 89.97 | 89.91 | 90.40 |
| 平移 4.5 m（25） | 84.93 | 81.95 | 82.02 | 86.42 |
| 旋转 4.5 m（35） | 70.04 | **78.48** | 66.56 | 72.06 |
| **加权** | **81.90** | **84.03** | **79.88** | **83.08** |

同一份 opencv 代码的另一轮完整矩阵为 near 90.89 / far 90.98 / translation 86.42 /
rotation 79.47（加权 **85.79**）；两轮差异来自平移/远静止的单发抽签，**旋转项两轮一致
78.5/79.5（基线 70.04，+8.4~+9.4）是确定提升**。hybrid 四项全部不低于其基线。
**已否决并回退**：200 Hz/120 Hz 定时保发（−2.5~−3.0）、慢速局部自适应阈值（延迟 30 ms →
旋转 −6.5 DPS）、粘连分割 v2、开火朝向门控 0.85（−22 DPS）、旋转 coast 200 ms、
平移 coast 80 / accel_psd 6 / sine 窗口 3200。

## 仿真器命中判定漏计修复（2026-11-27）

此前被记为“旋转靶环境上限”的 swept `QueryFailure` 已定位为**仿真器命中判定 bug**，并按项目负责人要求修复：
Parry 的 `Failed/OutOfIterations` 结果被旧代码扩大成整发失败；另有线性查询浅擦装甲板时静默返回 `None` 的第二类漏检。
修复后真实日志回放 **117/117** 发被丢弃的弹丸恢复为有效接触（103 Armor + 14 边缘 Body）；现场闭环 A/B（同一训练程序、旋转 4.5 m、2×20 s）
面板命中率 **64.74% / 67.53% → 90.97% / 90.91%**，DPS **50.17 / 51.66 → 70.03 / 69.53**，
`QueryFailure` **104 → 0**，固定步 p95 2.15 → 2.56 ms。计分语义、配置、靶运动与开火规则未改。

详见 [仿真器命中判定漏计修复报告](docs/simulator_hit_detection_fix.md)（含诊断、解析 oracle、日志回放与复现命令）。
修复前带 QF 的历史分数与修复后**不可直接混表**。

## Round 23 验收整改与验证（2026-11-27）

依据 [2026-11-26 验收报告](docs/final_acceptance_report_20261126.md) 的问题清单完成整改，全程按
"不违反官方规则、不降低 DPS/命中率/稳定性"执行，所有改动经同日 A/B 验证，退步项已回退。
详见 [整改验证报告](docs/final_acceptance_report_20261127.md) · [A/B 记录](docs/fix_ab_results_20261127.md) ·
[整改状态](docs/fix_status_20261127.md) · [证据包](submission/final_acceptance_20261127/README.md)。

- **P0 崩溃修复**：修复 lesson04_runtime.cpp 中 PnP 候选全空时的空指针（bloom=0.5 曾 100% SIGSEGV）；
  bloom 回归通过，最终矩阵 8 会话 0 崩溃。
- **官方四项（2026-11-27，2×20 s best of 2，default 配置）**：opencv 加权 **75.11**（同日基线 71.73）；
  hybrid 加权 **75.91**（基线 69.24），16/16 attempt 有效。
- **关键提升**：旋转 rotation_used 覆盖率 51–56%→76–79%、旋转 best DPS 42.22→48.18（opencv）；
  hybrid 异步分类后远静止 82.45→90.40、平移 79.96→83.44、旋转 42.22→53.69；
  发布链路 completion-wake+republish 使 result_age p99 下降 18–95 ms；history_ms 2600 使正弦窗真正生效
  （平移 best 83.36→87.99）；target_filter/history/max_range 配置首次真正生效。
- **被数据否决并回退**：发布"每结果单发"、mesh 精修 10 迭代（旋转回退）、hybrid depth 600、
  W6 fallback 默认开启；均保留开关。
- 正式计分仍建议 opencv 线；hybrid 仅用于答辩/自由演示（需 CUDA/权重/仓库外模型）。

## Round 11 静止/近静止自适应 coasting（2026-11-25）

把漏检 coasting 拆成静止/近静止 100 ms、运动 50 ms：`|v| < 0.25 m/s` 时用
`coast_static_ms: 100`，运动目标仍用 `coast_ms: 50`。同一官方四项协议、每项两次取高：

| 项目 | OpenCV 最好 / 均值 DPS | Hybrid 最好 / 均值 DPS |
|---|---:|---:|
| 静止 3 m | 90.39 / 89.90（基线 89.90 / 89.66） | 90.39 / 90.14（基线 89.90 / 89.69） |
| 静止 6 m | 90.90 / 87.42（基线 89.90 / 80.21） | 89.39 / 89.15（基线 88.91 / 78.00） |
| 平移 4.5 m | 74.01 / 72.02（基线 69.04 / 66.31） | 77.48 / 75.99（基线 68.55 / 65.56） |
| 旋转 4.5 m | 25.83 / 25.08（基线 28.81 / 25.34） | 25.83 / 25.58（基线 25.33 / 23.60） |
| **加权 20/20/25/35** | **63.80 / 62.25（基线 63.30 / 59.42）** | **64.37 / 63.81（基线 61.76 / 58.19）** |

旋转靶仍是方差最大、最弱的一项；OpenCV 的 −2.98 最好值属单次 session 波动，代码路径在旋转靶上
仍为 50 ms。报告、逐次分数、负结果与复现入口见
[Round 11 报告](docs/round11_optimization_report.md) ·
[证据包](submission/round11_20261125/README.md)。

## Round 13 旋转靶攻坚与四项复验（2026-11-25）

本轮先做**真值回放的逐发归因**，再按根因改检测、跟踪、预测与火控。三项关键发现：

1. 旋转靶失分主因是检测层把相邻两块板的内侧灯条配成"跨板伪装甲"（`bar_horizontal`
   双峰：真实小板 ≤2.83，伪配对 ≥3.2；38.6% 的跟踪帧锁在伪板心上）。这是上一轮
   "整车模型做不出来"的真正原因。
2. 竖直方向有 **32 mm** 系统偏置（静止 3 m / 6 m 弹着点都在板心上方 41 mm，
   p10–p90 < 1 mm），垂直余量被压成 +19/−102 mm。
3. 仿真器 swept 命中查询在旋转靶上约 **29% QueryFailure**：几何回放显示本轮 88% 的
   射击本来就命中正对板，其中 29% 被判无效 → **面板命中率天花板约 63–65%**。

落地：跨板伪配对剔除（比例门限 + 灯条长度约束）、ROI 低阈值兜底（闭环空检率
21%→0.15%）、整车旋转状态估计（转轴/半径/角速度/相位，方位角域拟合抗 ±0.35 m
距离噪声）、命中时刻最正对选板（0.10 迟滞）、竖直偏置标定、弹道距离 EMA、
指令"算完即发"。

| 项（权重） | 基线 best/mean DPS | Round 13 best/mean DPS | 命中率 |
|---|---:|---:|---:|
| 静止 3 m（20） | 89.90 / 87.42 | **90.36 / 90.36** | 100% → **100.0 / 99.5%** |
| 静止 6 m（20） | 89.90 / 88.91 | **90.89 / 89.97** | 96–100% → **100 / 100%** |
| 平移 4.5 m（25） | 72.58 / 74.54 | **82.37 / 79.63** | 84.9–90.1% → **92.7 / 88.5%** |
| 旋转 4.5 m（35） | 21.86 / 22.85 | **45.93 / 44.18** | **28–29% → 60.9 / 59.7%** |
| hybrid 平移/旋转 | — | 75.88/74.39 · 42.44/42.44 | **88.9/83.9% · 62.0/57.8%** |

静止 3 m 已 100% 命中、DPS 90.97（仿真器 10 Hz 射速上限的 91%）；远静止 99.4%；
平移 77%；旋转 63.4%。旋转的剩余差距几乎全部是仿真器 swept 查询失败（见报告 §1.5）。
DPS 加权（20/20/25/35）从基线 62.2 提到 **65.7**，旋转单项 +89%。

报告：[Round 13 优化报告](docs/round13_optimization_report.md) ·
[创新点逐条落地](docs/round13_innovation_checklist.md) ·
证据包：`submission/round13_20261125/` ·
复现：`MODES="opencv hybrid" bash experiments/round13/run_final_matrix.sh OUT`

## Round 12 P1/P2 工程落地（2026-11-25）

本轮落地自适应 coast A/B、开火率/延迟/抖动诊断、Hybrid CPU ONNX 回退与 CLAHE/置信度/推理预算开关、二次阻力弹道、CPU 硬例回放；旋转整车状态估计的三条路线均未通过增益门槛，未并入默认。
默认配置仍为 `coast_static_ms=100`，本轮官方四项加权与 Round 11 基线差异在旋转单次方差内，**不宣称稳定 DPS 提升**。
详见 [Round 12 报告](docs/round12_p1p2_report.md) · [证据包](submission/round12_20261125/README.md)。

## Part2B 自瞄双线优化（2026-11-25）

在 Part2A 基础上做“按项提升”：4.5 m 平移靶引入匹配提前量在线验证的运动模型库（匀速/二次/正弦，
整车旋转模型因板法线相位不可信默认关闭），并加入 50 ms 短时 coasting、俯仰限位、分辨率自适应与
开火指令短间隙容忍。同一环境、同一协议对冻结基线 818f0cc7 的 A/B：

| 考核项 | 冻结基线 | 本轮 | 变化 |
|---|---|---|---|
| 远静止 6 m（opencv） | 82.94 / 89.41 | 89.90 / 89.89 | 最差一次 +8%，两次均吃满上限 |
| 中距平移 4.5 m（opencv） | 35.79 / 38.25 | 66.55 / 50.17 | +66% / +31% |
| 中距旋转 4.5 m（opencv） | 19.87–22.35 | 23.84 / 22.85 | 最好 +7%，最差 +43% |
| 中距平移 4.5 m（hybrid） | 37.25 / 35.76 | 61.09 / 46.73 | +64% / +31% |

- 报告：[docs/part2b_optimization_report.md](docs/part2b_optimization_report.md)
- 实验台账：[experiments/notes/round7_20261125.md](experiments/notes/round7_20261125.md)
- 现场启动（含开火）：`bash scripts/run_realtime.sh --mode opencv --fire`
  正式计分建议用 opencv 线（每项都不低于 hybrid，且不依赖 CUDA/权重）；hybrid 线用于答辩与自由演示。

## Part2A 自瞄双线优化（2026-11-24）

在第三~五讲骨架上完成双线（OpenCV + 神经网络）自瞄优化与可复现验收。摘要（3 m 教学场景、20 s 计分窗口）：

| 场景 | 优化前（冻结基线） | 优化后（最终矩阵 818f0cc7，2 attempts×20 s×2 session） |
|---|---|---|
| 静止靶 3 m | 100%，DPS 88.4–89.4 | 100%，DPS 88.9–89.9 |
| 平移靶 3 m | 92.8–93.3%，DPS 76.5–78.0 | 89.2–96.4%，DPS 70.0–80.0 |
| 旋转靶 3 m | 42–48%，DPS 16.4–18.9（mean 18.3） | 29.6–39.8%，DPS 16.9–25.3（mean 20.9，+14%） |
| 静止 4.5 m | 0 命中（弹着全打靶前课桌） | 97.2–100%，DPS 85.9–88.5 |
| 静止 6 m | 0 发射（检测门限失效） | 96.5–97.9%，DPS 67.5–68.0 |
| hybrid（NN）3 m | 平移 0 发射/0 命中 | 静止 100%、平移 98.2%（DPS 83.5/82.4）、旋转 41.4–46.5%（DPS 26.3–29.3） |

核心改动：相机/枪口外参修正（瞄准原点）、旋转靶换板重捕 + 开火门控重构、跨板伪配对抑制、hybrid 后端修复（网络判数字+实测颜色+多尺度+回退）、远距离细灯条兜底（连续空检门控），以及可复现闭环实验台（`experiments/`）。

- 详细报告：[docs/part2a_optimization_report.md](docs/part2a_optimization_report.md)
- 实验台账与统一口径：[experiments/notes/README.md](experiments/notes/README.md)
- 复现命令：见报告第 5 节（`experiments/run.sh` 闭环、`experiments/analyze_run.py` 离线分析）

## 第四讲实现与验收（2026-11-15）

第四讲现已接入选板、IPPE 双候选位姿、灯条网格观测修正、基础状态机、匀速估速及可配置预测。原有第三讲检测代码保持不变。下方历史骨架描述保留供课程追溯；当前状态以 [第四讲验收报告](docs/lesson04_acceptance_report.md) 为准。

```bash
bash scripts/build_training.sh
# 显示正常实时检测/跟踪，沿用原 ROS2 图像与 IMU 输入
bash scripts/run_simulator.sh
# 另一终端
bash scripts/run_training.sh
```

参数位于 `configs/lesson04.yaml`；其模型针对直立仿真资产，纯 Pose 几何未获该观测模型支持。独立验收入口读取实际 PNG/同包元数据，目标真值只进入误差评价；与原 IO 的最近反馈配对限制分开记录。

```bash
# 复查最终录屏对应的真实输入；输出为独立 CSV/YAML，不覆盖原证据
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
./build/lesson04_demo \
  submission/lesson04_evidence/run04/part2c2_dataset_1794757461917841187-33555 \
  configs/lesson04.yaml /tmp/lesson04_review --no-gui
```

完整重采集需先构建当前 ROS2 仿真器（保持现有依赖，不必重新生成资产）：

```bash
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
cargo +1.95.0 build --manifest-path simulation/simulator/Cargo.toml \
  --release --locked --offline --no-default-features --features ros2 -j2
# 在未运行其他本任务仿真进程时使用一个新的名称；脚本拒绝覆盖视频
bash scripts/run_lesson04_acceptance.sh --run-name review01 --video lesson04_review01.mp4
```

该脚本通过本机 X11/GStreamer 录制真实程序窗口，使用独立仿真配置副本关闭自动瞄准，不连接真实硬件；自动选择静止靶和平移靶。现有系统 OpenCV 提供 H.264 编码，不依赖额外安装 FFmpeg。测试方式为 CMake 开启 `-DBUILD_LESSON04_PNP_TEST=ON` 后运行 `ctest --test-dir build --output-on-failure`。

交付物：`submission/lesson04_demo.mp4`、`submission/screenshots/lesson04_static.png`、`submission/screenshots/lesson04_translation.png`、`submission/learning_summary.md`。另见 [算法说明](docs/lesson04_algorithm_notes.md)、[开源对比](docs/lesson04_open_source_comparison.md)、[开发基线](docs/lesson04_engineering_baseline.md)。

本仓库是面向学员的自瞄教学骨架。

## 目录结构

```text
hnurmvision-training/
├── CMakeLists.txt              # 培训主程序构建配置
├── README.md
├── configs/
│   └── simulation.yaml         # 显示、发射许可、相机内参和坐标变换
├── include/
│   ├── lessons.hpp             # 第二至第五讲函数声明
│   ├── tracking_state.hpp      # 第四讲跨帧状态
│   └── types.hpp               # 各讲之间传递的数据类型
├── io/
│   ├── config.cpp/.hpp         # YAML 读取和校验
│   └── io_context.hpp          # 第二讲 IO 状态与四个操作声明
├── lessons/
│   ├── lesson02_io.cpp         # 第二讲：仿真 IO
│   ├── lesson03_detection.cpp  # 第三讲：装甲板检测
│   ├── lesson04_tracking.cpp   # 第四讲：位姿与跟踪
│   └── lesson05_aiming.cpp     # 第五讲：弹道与瞄准
├── src/
│   └── main.cpp                # 单线程顺序主循环
├── scripts/                    # 构建和启动入口
├── docs/                       # 课程讲义和仿真环境简介
├── experiments/                # 实验及复核工具
├── submission/                 # 作业提交、考核记录及索引
└── simulation/
    ├── simulator/              # Bevy 仿真器源码、资产和 config.toml
    ├── ros2/                   # 仿真通信使用的 hnurm_interfaces
    └── tools/                  # 场地生成辅助工具
```

## 编译

### 环境要求

- Ubuntu 22.04
- ROS2 Humble、colcon、ament_cmake
- CMake、支持 C++17 的编译器
- OpenCV、Eigen3、yaml-cpp
- Rustup 和 Rust 1.95.0（只在编译仿真器时需要）

#### hybrid（神经网络）线的额外依赖（opencv 线不需要）

正式计分推荐 opencv 线（不依赖 CUDA/权重，见上文 Part2B）；hybrid 仅用于答辩/自由演示，额外需要：

- **CUDA GPU 与可用的 NVIDIA 驱动/CUDA runtime**：`scripts/run_realtime.sh --mode hybrid` 默认启动
  `scripts/pose_gpu_server.py`（PyTorch/Ultralytics worker）。无 GPU 时可用 `--device cpu` 回退
  OpenCV DNN 跑 640 ONNX，但 640 推理无法实时，不可用于闭环成绩。
- **Python 3 + torch + ultralytics**：默认解释器 `$HOME/miniforge3/envs/rm-vision/bin/python`，
  可用 `--python` / `RM_POSE_PYTHON` 覆盖（`scripts/run_realtime.sh:4`）。仓库不提供该环境。
- **仓库外权重/模型**（均不在 git 中，需自备并记录 SHA-256；换机器不可直接复现）：
  - CUDA 权重：`models/armor_pose.pt`，缺省回退
    `../week3/week3_submission/03_improved_pose/weights/best.pt`
    （`scripts/run_realtime.sh:97-104`，可用 `--weights` / `RM_POSE_WEIGHTS` 覆盖）；
    `experiments/bench.py:43` 的 hybrid 默认权重同样是该绝对路径。
  - CPU 回退模型：`models/armor_pose_640.onnx`，缺省回退
    `../hnurmvision_edu-model/models/armor_pose_640.onnx`
    （`scripts/run_realtime.sh:50-53`，可用 `RM_POSE_ONNX` 覆盖）。
- 启动示例：`bash scripts/run_realtime.sh --mode hybrid --weights /path/to/best.pt --python /path/to/python --device cuda`。
- 闭环 bench 的 hybrid 分支会校验 worker 上报的权重 SHA-256（`experiments/bench.py:536-538`），
  权重不一致直接退出；证据包必须记录该哈希（见 `submission/final_acceptance_20261127/README.md`）。

所有命令都在仓库根目录执行。首次使用时先编译主程序及 ROS2 消息，再编译仿真器。

### 1. 编译培训主程序

```bash
./scripts/build_training.sh
```

该脚本依次完成：

1. 编译 `simulation/ros2/hnurm_interfaces`；
2. 配置根目录 CMake 工程；
3. 生成 `build/training`。

### 2. 编译仿真器

```bash
./scripts/build_simulator.sh
```

该脚本会生成教学场地、以 ROS2 特性编译 Bevy 仿真器，并生成：

```text
simulation/simulator/bin/daedalus
```

首次编译时间较长。修改仿真器 Rust 源码、资产生成逻辑或 ROS2 接口后需要重新执行；只修改
`lessons/`、`io/` 或 `src/` 时，重新执行 `build_training.sh`。

## 运行指南

运行时需要两个终端，并且两个终端都位于仓库根目录。

### 终端 1：启动仿真器

```bash
./scripts/run_simulator.sh
```

看到仿真窗口和训练场地后，再启动培训程序。脚本会自动配置 ROS2 环境、
`ROS_DOMAIN_ID=89`、动态库路径和仿真资产路径。

### 终端 2：启动培训程序

```bash
./scripts/run_training.sh
```

该脚本使用 `configs/simulation.yaml` 启动 `build/training`。初始骨架等待输入，按 Ctrl+C 退出；此时没有图像窗口和 ROS2 通信。


### 退出

- 完成第二讲并显示图像后，在培训图像窗口按 `q` 或 `Esc`；
- 或在对应终端按 `Ctrl+C`；
- 建议先退出培训程序，再关闭仿真器。

### 常用配置

运行配置位于 `configs/simulation.yaml`；学员还需要完成 `lessons/` 和 IO 骨架：

- `display`：是否显示培训图像窗口；
- `allow_fire`：是否允许最终发射，默认 `false`；
- 相机内参、畸变参数和相机到云台的坐标变换。

仿真场景和靶车由 `simulation/simulator/config.toml` 配置。`[training] enabled=true` 时生成
教学观察车和训练靶，设为 `false` 时回到手动场景。

## 第一讲本地验证记录

- 培训主程序和 Daedalus 仿真器分别通过 `./scripts/build_training.sh`、`./scripts/build_simulator.sh` 构建。
- 运行时使用两个终端，先启动仿真器，再启动培训程序。
- 当前培训 IO 仍是初始骨架，`read()` 尚未提供图像输入；启动仿真器不代表培训程序已经实现图像输入、检测、跟踪和瞄准功能。