# 双策略自瞄验收综合简报（验收官用）

> **用途**：作为"rm 项目验收考核官"任务的文档综合产出，供最终验收报告与答辩直接引用。
> **仓库**：`/home/minsu/RM/hnurmvision_edu`，分支 `round12-delivery`，HEAD `f03332a`（2026-11-26 20:33 +08:00）。
> **证据截止**：2026-11-26 20:39（Asia/Shanghai）。
> **方法**：只读文档/配置/归档 JSON 与轻量文本统计，未运行仿真器、bench、编译或 GPU 任务；未修改任何代码、配置、实验数据。引用格式为 `仓库相对路径:行`。
> **构建状态**：`build/training` SHA-256 `157830322f8d268000d01e33ce1dd4e081ab59e8b4e8725810f0f8411b7f97d1`（20:23 构建）。HEAD 之后仅改 `configs/lesson05_tracking.yaml` 的运行期读取项（见 5.2），无需要重建。

---

## 0. 给验收官的 30 秒结论

1. **默认正式线应选 OpenCV 线**（A 线）：不依赖 GPU/权重/同级工程目录，四项历史最好值为近静止 ≈90–92 DPS/100%、远静止 ≈90–92 DPS/100%、平移 4.5 m ≈83–88 DPS/92–98%、旋转 4.5 m ≈41–46 DPS/56–61%；加权 DPS 代理分从冻结基线 62.2–63.3 提升到 72.9（报告口径峰值）。
2. **旋转项的剩余差距主要不是瞄准问题**：仿真器 swept 查询以 QueryFailure 丢弃整发（最新会话占 Armor+QF 的 33.3%），几何命中 81–84%，面板命中率上限约 63–71%；"门控"与 DPS 无关（子弹免费、射频固定 10 Hz），调开火门控只会交换命中率与 DPS。
3. **当前最大未解风险是平移场景训练进程 SIGSEGV（不是仿真器 SIGABRT）**：最近 139 个 run 目录中 14 次训练进程 `returncode=-11`，全部发生在 translation；285 次 attempt 中 17 次无效（6.0%），最近一次 2026-11-26 20:31（`r61_sin26` translation_2 @18.976 s）。现场两次机会若被崩溃吃掉一次，25 分平移项直接受影响。
4. **hybrid（B 线）的定位是答辩/自由演示证据链，而不是面板 DPS**：与 A 线共用同一条 PnP/跟踪/瞄准链路，只有检测前端不同；其平移最好 80.4 DPS/92.5%、旋转最好 45.2 DPS/62.3%，但需要 CUDA、Python(ultralytics/torch)、第三讲权重与两个**仓库外同级目录**，且评估脚本默认不会自动切换到 hybrid 专用 yaml（1.3、5 R5）。
5. **证据一致性是验收前必须补的硬缺口**：`submission/` 里的四项矩阵停留在 Round 13/14/16（`round14`/`round16` 的 `matrix.md` 标题仍写"Round 13"），与报告最新数字不一致；HEAD `f03332a` 与 Round 22 的具体 A/B 数值无法在仓库内证据中逐项对上（5.2）。正式提交前应以**最终二进制**重跑一次官方四项并归档。

---

## 1. 两条策略的定义与差异

### 1.1 基本定位

考核文档要求"传统视觉或神经网络二选一"即可（`docs/dual_line_assessment.md:10`）；本仓库实现为两条**共享后端、只换检测前端**的线（`docs/round13_optimization_report.md:186-187`、`docs/course_acceptance_checklist.md:3`）：

| 维度 | A = OpenCV 传统视觉线（默认） | B = Hybrid 神经网络线 |
|---|---|---|
| 检测前端 | 灯条检测：B−R 差分 → 阈值 → 轮廓 → `minAreaRect` 长轴端点 → 灯条配对（竖直/水平比例/长宽比/方向门限），代码 `lessons/lesson03_detection.cpp`（配对入口 `pair_light_masks`） | 同一套 OpenCV 几何灯条 + 位姿网络判数字（YOLO Pose26：`nc=14`、4 关键点），网络只判数字，队伍颜色用当前帧灯条实测 B−R 差分合成；未确认时 `class_id=-1` 回退几何。代码 `src/main.cpp:38-73`、`lessons/lesson03_detection.cpp:389-403,433-450` |
| 共享后端 | `src/lesson04_runtime.cpp`（PnP/跟踪/旋转模型/滤波）、`lessons/lesson04_tracking.cpp`（IPPE）、`lessons/lesson05_aiming.cpp`（弹道/火控指令）、`src/rotation_model.cpp`、`src/target_filter.cpp`、`src/motion_predictor.cpp` | 同左（检测前端之后完全共用） |
| 模型权重 | 无 | `best.pt`（课程第三讲 `03_improved_pose/weights/best.pt`），SHA-256 `e21b731f46ee78efed4e5ce046efb712d6ab00c0767bd9da9a78372e38f4fc8f`；CPU 回退 ONNX `armor_pose_640.onnx` SHA-256 `d1f6190826a6f92f94e2a58840c67c47094e194cfb535b1aa7a88479600f615b`（`scripts/run_realtime.sh:98-101`、`/home/minsu/RM/hnurmvision_edu-model/models/SHA256SUMS`） |
| 运行时依赖 | ROS 2 Humble、OpenCV 4.5.4、Eigen3、yaml-cpp、X11 教学仿真器（`README.md:178-182`） | 额外：`~/miniforge3/envs/rm-vision/bin/python`（torch + ultralytics + numpy）、**CUDA GPU**（RTX 5070 Laptop，`scripts/pose_gpu_server.py:50-53` 缺 CUDA 直接报错、不静默回退）、UDS 位姿服务（每请求 4.9 MB 原始张量、≈8.4 ms/次，`docs/round22_latency_detection_research.md:14`）、权重/ONNX 在**仓库外同级目录**（仓库内无 `models/`） |
| 默认启动 | `scripts/run_realtime.sh:9` `MODE=opencv`；`scripts/run_realtime.sh:7` 默认跟踪配置 `configs/lesson05_tracking.yaml` | `bash scripts/run_realtime.sh --mode hybrid`（`--device auto` 有 nvidia-smi 才走 CUDA，否则 CPU ONNX，`scripts/run_realtime.sh:47-52`） |
| 考核建议 | **正式计分用 A 线**：每项不低于 B 线、无 CUDA/权重/同级目录依赖（`docs/part2b_optimization_report.md:23-28`、`experiments/notes/round7_20261125.md:67-69`） | 用于答辩/自由演示：神经网络判编号 + 颜色融合、跨光照编号稳定性证据 |

### 1.2 当前默认配置关键参数（OpenCV 线，HEAD）

配置来源：`configs/lesson05_tracking.yaml`、`configs/simulation.yaml`。

| 类别 | 参数 | 当前值 | 说明/证据 |
|---|---|---|---|
| 计分/安全 | `allow_fire` | `false`（仓库默认） | 评估脚本在临时副本里置 true（`experiments/bench.py:360-365`）；现场需 `--fire` |
| 显示 | `display` | `true` | 仓库与全部归档/最新 run 的 simulation.yaml 均为 true（`configs/simulation.yaml:2`）；影响 5.2 中 T3 结论 |
| 火控容差 | `fire_tolerance_rad` / `fire_pitch_tolerance_rad` / `fire_command_jump_rad` | 0.016 / 0.007 / 0.05 | `configs/simulation.yaml:7-9`；放宽实测更差 |
| 检测 | `detection.max_bar_ratio` / `prefer_adjacent` / `lightbar_subpixel` / `split_merged_bars` | 3.0 / false / false / false | `configs/simulation.yaml:16-26`；后两项均为"已实现、A/B 退化或不确定、默认关" |
| 相机 | 内参 fx=fy=1303.675、cx=720、cy=540、零畸变；`t_camera2gimbal=[-0.0393,0.0002,0.0930]` | — | `configs/simulation.yaml:29-32,47`；枪口原点修正，勿改回 0（4.5 m 静止 0 命中根因，`docs/part2a_optimization_report.md:44-48`） |
| 跟踪 | `confirm_frames` / `temp_lost_s` / `association_gate_px` / `max_target_range_m` | 2 / 0.3 / 100 / 8.0 | `configs/lesson05_tracking.yaml:3-13` |
| 预测 | `prediction_horizon_ms` / `aim_lead_ms` / `aim_lead_bias_ms` | 250 / 5 / **+45** | `configs/lesson05_tracking.yaml:3,18,169`；+45 由 395 发弹着回归标定（斜率 0.0473→0.0056，`docs/round13_optimization_report.md:366-382`）；注意注释的物理描述与代码符号口径不一致（5.2） |
| 竖直偏置 | `aim_vertical_bias_mm` | 32 | `configs/lesson05_tracking.yaml:165`；静态 3/6 m 弹着点系统偏高 41 mm |
| coast | `coast_ms` / `coast_static_ms` / `coast_rotation_ms` | 50 / 100 / 120 | `configs/lesson05_tracking.yaml:118-139`；80/100/120 A/B 取 100（`docs/round12_p1p2_report.md:30-38`） |
| 运动模型 | `sinusoid_window_ms` / `validation_horizon_ms` / `max_error_mm` / `turret` / `smooth_range` | **2600** / 200 / **80** / false / true | `configs/lesson05_tracking.yaml:97-114`；2.6 s 窗为 HEAD 最新改动（仍存争议，5.2） |
| 目标滤波 | `lateral_sigma_mm` / `depth_sigma_mm` / `accel_psd` / `lateral_outlier_mm` | 20 / 350 / 3.0 / 80 | `configs/lesson05_tracking.yaml:129-134`；各向异性卡尔曼，平移 66%→97% 的关键（`docs/round13_optimization_report.md:261-281`） |
| 旋转模型 | `rotation_model.enabled` / `window_ms` / `nominal_radius_m` / `min_normal_azimuth_span_deg` | true / 1200 / 0.21 / 18 | `configs/lesson05_tracking.yaml:151-160`；法线方位角跨度≥18° 用于拒绝"假旋转"（`docs/round20_research_synthesis.md:35`） |
| 选板 | `aim_slot_hysteresis` / `aim_slot_lookahead_ms` / `fire_min_facing` | 0.10 / 0 / 0.5 | `configs/lesson05_tracking.yaml:172-186`；`fire_min_facing` 数学上永不生效（3.2） |
| PnP 选解 | `pnp_joint_selection` / `pnp_branch_margin_px` / `pnp_branch_switch_margin` | false / 2.0 / 0.5 | `configs/lesson05_tracking.yaml:180-182`；IPPE 双解+迭代并集，闭环无收益默认关 |

### 1.3 hybrid 专用配置与配置漂移（重点）

`configs/lesson05_tracking_hybrid.yaml` 是 B 线专用跟踪配置，本意只调大深度测量噪声（`depth_sigma_mm 600`）（`docs/hybrid_tracking_config.md:19-31`）。但当前该文件**落后于 OpenCV 默认配置**：

| 键 | OpenCV 默认 | hybrid yaml | 影响 |
|---|---:|---:|---|
| `motion_model.max_error_mm` | 80（`configs/lesson05_tracking.yaml:107`） | **60**（`configs/lesson05_tracking_hybrid.yaml:100`） | 按 Round 20 结论，60 会让平移 7–16% 帧退化为无模型（`docs/round20_research_synthesis.md:36`） |
| `motion_model.sinusoid_window_ms` | 2600（`configs/lesson05_tracking.yaml:103`） | **缺失 → 代码默认 2.0 s**（`include/motion_predictor.hpp:86`） | 不享受 HEAD 的正弦窗收益 |
| `coast_static_ms` | 仅 100（已合并，`configs/lesson05_tracking.yaml:122-123`） | **重复两次：250 行 115、100 行 131**（后者生效） | 与 Round 20 "配置卫生"修复未同步；实际行为 100 ms，但含误导 |
| `target_filter.depth_sigma_mm` | 350 | 600（`configs/lesson05_tracking_hybrid.yaml:123`） | 唯一按设计不同的项 |

- `docs/hybrid_tracking_config.md:40` 声称"两个配置只差一行（depth_sigma_mm），其余完全一致"——**当前已不成立**。
- 证据链缺口：本仓库归档的 hybrid run 全部使用 OpenCV 默认 yaml（例如 `submission/round16_20261126/hybrid_motion/tracking_config.yaml` 中为 `depth_sigma_mm: 350`）；Round 20 报告的 hybrid 复测（`docs/round20_research_synthesis.md:57-66`）使用的 hybrid yaml **没有归档进仓库**。`experiments/run_assessment.sh:13-15,25` 对两种模式共用同一个 `--tracking`，`scripts/run_realtime.sh:7` 默认也指向 OpenCV yaml，即**默认入口不会自动选 hybrid 专用配置**。
- 结论：B 线当前的面板成绩是按"opencv yaml + depth 600 手动覆盖"这一不统一口径得到的；现场若用 `--mode hybrid` 而忘了 `--tracking`，实际用的是 A 线的跟踪参数。

---

## 2. 四项考核数据汇总

### 2.1 测试协议

**官方规则**（`/home/minsu/桌面/总结与考核.md`，本仓库多份文档引用）：

- 基本功能 4 项 = 3 种运动状态 × 3 档距离组合：静止近、静止远、平移中、旋转中（`总结与考核.md:113-121`）。
- 单项 DPS = 统计时段有效命中伤害 ÷ 统计时长（`:125-129`）；每项**测 2 次取较高**（`:158-160`）；顺序为先静止（近→远）、后平移、最后旋转（`:166`）；计分期间不得手动干预云台/开火/参数，允许测试开始前改 yaml；程序崩溃/失去响应可在重启后使用第二次机会（`:160-166`）。
- 单项归一化 `s_i = min(DPS_i / DPS_ref_i, 1)`，`DPS_ref_i` = **同场全体考生该项 DPS 的 90% 分位**；总分 `Σ w_i·s_i`，权重 20/20/25/35（`:131-152`）。
- **注意**：距离与速度是示例，以考核当天现场统一参数为准（`:121`）。本仓库的 3 m/6 m/4.5 m 只是演练值。

**本地演练协议**（`experiments/run_assessment.sh`）：

| 项 | 本地设置 | 命令/证据 |
|---|---|---|
| 近静止 | 3.0 m（`training.targets_x=-8.0`），20 s × 2 | `experiments/run_assessment.sh:28` |
| 远静止 | 6.0 m（`targets_x=-5.0`），20 s × 2 | `experiments/run_assessment.sh:29` |
| 中距平移 | 4.5 m（`targets_x=-6.5`），正弦往复 A=0.5 m、周期 π（峰值 1.0 m/s），20 s × 2 | `experiments/run_assessment.sh:30-31` |
| 中距旋转 | 4.5 m，2.0 rad/s，20 s × 2 | `experiments/run_assessment.sh:32` |
| 串行锁 | `--lock` 全局 flock，禁止并行污染 | `experiments/notes/README.md:104` |
| 开火 | bench 在输出目录的 simulation.yaml 临时把 `allow_fire` 置 true | `experiments/bench.py:360-365` |
| 计分 | 只用仿真器面板（F9 导出 + 面板截图 + 计分窗口校验） | `experiments/notes/README.md:19-20` |
| 自动重试 | `--attempt-retries 0`（正式口径不做自动重试） | `experiments/run_assessment.sh:15` |
| 槽位校验 | 用 `hits.jsonl` 的 launch `selected` 槽位剔除"假旋转"会话 | `docs/round13_optimization_report.md:386-397` |

### 2.2 历史唯一完整的 16 次面板演练（2026-11-24，冻结二进制 818f0cc7，旧仿真构建 8a83c8cb）

来源：`docs/dual_line_assessment.md:19-26`，原始逐次数据 `submission/assessment_20261124_irK8Rd/assessment_verification.json` 与各 `*_scores.json`。**16 次全部有效、未串槽**；两线依次跑四项。

| 项目（权重） | 距离/条件 | OpenCV 两次 DPS（命中率） | OpenCV 取高 | Hybrid 两次 DPS（命中率） | Hybrid 取高 |
|---|---|---|---:|---|---:|
| 近静止（20） | 3.0 m | 90.40（100%）/ 90.89（100%） | **90.89** | 90.40（100%）/ 90.40（100%） | **90.40** |
| 远静止（20） | 6.0 m | 76.49（97.47%）/ 90.97（100%） | **90.97** | 67.11（94.41%）/ 84.43（99.42%） | **84.43** |
| 中距平移（25） | 4.5 m，1 m/s 正弦 | 42.25（53.12%）/ 44.74（55.90%） | **44.74** | 42.22（53.46%）/ 40.23（51.92%） | **42.22** |
| 中距旋转（35） | 4.5 m，2 rad/s | 18.38（23.57%）/ 21.85（28.21%） | **21.85** | 26.84（36.49%）/ 23.34（31.76%） | **26.84** |
| 加权 DPS 代理 | — | — | **55.20**（复算） | — | **54.92**（复算） |

- 该构建被报告明确标注为"不能直接与今天结果比较"：训练程序 818f0cc7 相同，但仿真器 `8a83c8cb` 与当前构建不是同一份二进制（`docs/part2b_optimization_report.md:36-37`）。
- 4.5 m 平移两线命中率约 52%–56%（`docs/dual_line_assessment.md:28`）——这是"旧代码在 4.5 m 的运动模型缺失"时代的数据，被 Round 13/16 的 89%–98% 取代。
- 同一次演练的 6 个计分会话里有 4 个在导出后关闭时 SIGABRT（OpenCV 3 次、Hybrid 1 次），计分不受影响（`docs/dual_line_assessment.md:26`、`docs/course_acceptance_checklist.md:28`）。本简报独立复核：6 个计分会话中恰为 4/6（见 4.1 核对表）。

### 2.3 当前代码线（Round 11 → HEAD）分项"最近/最好"

> 下列数字来自不同 session、不同中间版本；**不能拼成一次正式四项成绩**，只作"能力区间 + 趋势"引用。正式分仍须现场同场 P90 归一化。

| 项目（权重） | OpenCV 历史最好（来源） | OpenCV 最近一次（来源） | Hybrid 历史最好（来源） | Hybrid 最近一次（来源） |
|---|---|---|---|---|
| 近静止 3 m（20） | **91.88 / 91.14 DPS，100%/100%**（Round 14，`docs/round13_optimization_report.md:236-243`） | 89.36 / 89.36 DPS，98.9%/98.9%（Round 22 T3，`docs/round22_latency_detection_research.md:28-30`）；HEAD 前最新近静止单跑 100%/100%、89.41/89.46（`/home/minsu/RM/r62_static/run_summary.json`） | ≈90.39 DPS，100%（Round 11，与 A 线共链路，`submission/round11_20261125/matrix.md:19`） | 未单独复测（共链路，≈A 线） |
| 远静止 6 m（20） | **91.88 / 91.14 DPS，100%/100%**（Round 14，同上） | 90.89 / 90.43 DPS，100%/100%（Round 16，`submission/round16_20261126/matrix.json`）；Round 21 验证态 89.36（提交 `ca48102`） | **89.39 / 89.15 DPS，100%**（Round 11，`submission/round11_20261125/matrix.md:20`） | A06 标记"现场复测仍缺"（`docs/course_acceptance_checklist.md:31`） |
| 中距平移 4.5 m（25） | **88.4 / 87.9 DPS，97.27%/97.25%**（Round 16 中间会话，`docs/round13_optimization_report.md:280`；复测 98.6% `:283`）；Round 17 干净会话 82.37/79.63 DPS，92.7%/88.5%（`:401-406`） | **84.5 / 83.4 DPS，95.0%/93.3%**（HEAD 前 2.6 s 窗，`/home/minsu/RM/r60_sin26/run_summary.json`）；Round 22 报 82.87/83.37 DPS、94.3%/95.4%（`docs/round22_latency_detection_research.md:29-30`） | **80.38 / 74.39 DPS，92.5%/88.7%**（Round 20，`docs/round20_research_synthesis.md:60-62`；未归档、用 hybrid yaml） | 同 Round 20；默认入口不会自动用 hybrid yaml（1.3） |
| 中距旋转 4.5 m（35） | **45.93 / 44.18 DPS，60.9%/59.7%**（Round 17，`docs/round13_optimization_report.md:401-407`）；Round 20 44.43/44.93、63.6%/60.8%（历史最好均值，`docs/round20_research_synthesis.md:42-46`） | 42.21 / 39.23 DPS，57.82%/55.24%（最新单跑，`/home/minsu/RM/r62_rot/run_summary.json`）；Round 22 报 53.8%/56.4%（非 QF 几何 81%/83%） | **45.20 / 40.00 DPS，62.3%/58.1%**（Round 14 矩阵，`submission/round14_20261126/matrix.json`）；Round 20 55.9%/53.6%（QF 36/44） | 同上（Round 20 之后未见 B 线新会话） |

补充说明：

- 单场景旋转会话最好曾到 **57.62/48.18 DPS、76.3%/68.3%**（同一二进制、同一场景），当时 QF 占 24%/35%——属于 QF 抽签偏低的会话，**不宜作为正式能力值**（`docs/round13_optimization_report.md:245-249`）。
- Round 18 的"同一会话连跑三项"（最接近官方流程）：静止 90.36/90.11 DPS、99.4%/99.5%；平移 81.87/80.88 DPS、92.1%/89.9%；旋转 42.44/41.94 DPS、59.4%/55.0%（`docs/round13_optimization_report.md:412-423`）。
- Round 21 提交（`ca48102`）确认"当前默认状态 = Round 20 验证态"：静止 99.4%/98.9%（DPS 89.86/89.36）、平移 89.9%/98.3%、旋转 60.9%/55.0%。

### 2.4 加权总分算法与当前代理分

**本地加权 DPS 代理**（报告与 `experiments/round11_matrix.py:20-23,58-62` 实际使用的算法，取每项两次较高值）：

```
W = 0.20·D_near + 0.20·D_far + 0.25·D_trans + 0.35·D_rot     （单位：DPS）
```

**正式量化分**（`/home/minsu/桌面/总结与考核.md:131-152`）：

```
S = Σ_i w_i · min(DPS_i / DPS_ref,i, 1)，  (w) = (20, 20, 25, 35) 分
DPS_ref,i = 同场全体考生第 i 项 DPS 的 90% 分位（现场才可得）
```

即：**本地加权 DPS 只是趋势代理，不能换算成正式分**；报告中的"加权 63.80/64.37/72.9"都是代理值。

复算核对（本简报按上式计算，与报告值一致）：

| 数据口径 | 四项取高 DPS（近/远/平移/旋转） | 加权代理 | 与报告一致？ |
|---|---|---:|---|
| Round 11 冻结基线（OpenCV） | 89.90 / 89.90 / 69.04 / 28.81 | **63.30** | 是（`docs/round11_optimization_report.md:41`） |
| Round 11 最终（OpenCV） | 90.39 / 90.90 / 74.01 / 25.83 | **63.80** | 是（同上） |
| Round 17 干净会话（OpenCV） | 90.36 / 90.89 / 82.37 / 45.93 | **72.92 ≈ 72.9** | 是（`docs/round13_optimization_report.md:410`） |
| Round 14 矩阵（OpenCV） | 91.88 / 91.88 / 70.53 / 41.25 | **68.81 ≈ 68.8** | 是（`docs/round13_optimization_report.md:252`） |
| 2026-11-24 16 次面板（OpenCV） | 90.89 / 90.97 / 44.74 / 21.85 | **55.20** | 本简报复算 |
| 当前 HEAD 可访问最新证据（跨会话拼接，仅参考） | 89.46（r62_static）/ 90.89（Round 16）/ 84.51（r60_sin26）/ 42.21（r62_rot） | **≈72.0** | 本简报复算（非单一会话） |

### 2.5 口径警告（写进报告时必带）

1. **跨仿真构建不可比**：2026-11-24 的 16 次面板用 daedalus `8a83c8cb`，与当前构建不同（`docs/part2b_optimization_report.md:36-37`）；不要拿 `dual_line_assessment` 的 44.74/21.85 直接和今天比。
2. **跨会话不可拼分**：每项只有 2×20 s，旋转靶 QF 抽签随会话波动（24%–36%），跨会话最好值拼接会产生虚高（报告自身也反复声明，如 `docs/round11_optimization_report.md:79-85`）。
3. **命中率 ≠ DPS**：面板 DPS 已含命中率与射速；手工摘录容易把第一次当高次、把命中率当 DPS（`docs/course_acceptance_checklist.md:26` A01），必须从原始面板复算。
4. **本地距离/速度是演练值**：现场以监考参数为准（`总结与考核.md:121`）。

---

## 3. 已知瓶颈与已用数据排除的方向

### 3.1 当前主瓶颈（按影响排序）

| # | 现象 | 量化证据 | 影响项 |
|---|---|---|---|
| B1 | 旋转靶 QueryFailure（swept 查询失败，整发不计伤害） | 几何回放：282/319 发（88.4%）本就命中正对板，其中 29% 被判 QF → 面板命中率上限 ≈63–65%（`docs/round13_optimization_report.md:77-92`）；Round 20 给出 65–71% 区间（`docs/round20_research_synthesis.md:78-80`） | 旋转 35 分 |
| B2 | 旋转靶斜视/粘连灯条导致的检测缺口 | 55° 以上贴边板两条灯条粘成 10–20 px 块被误配，整段 200–300 ms 无检测；空检帧 12–19%（`docs/round13_optimization_report.md:253-259`、`:341-364`） | 旋转 |
| B3 | QF 抽签造成会话方差 | 最新会话逐发归因：Armor 234 / Body 25 / Environment 20 / QueryFailure 117；QF 占（Armor+QF）33.3%（`/home/minsu/RM/r62_rot/hits.jsonl`，本简报统计）；历史 24%–36% | 旋转（单次 2 次机会也压不住） |
| B4 | 静止靶射频量化上限 | 10 Hz 理论上限；最新静止 180 发/20.12 s = **8.95 Hz**（`/home/minsu/RM/r62_static/run_summary.json`）；Round 20 实测 9.09 Hz，104 个 116.7 ms 间隔中 97 个在死区窗口内已有 `can_fire=1`，瓶颈是"60 fps 渲染 × 100 ms 冷却"的量化（`docs/round20_research_synthesis.md:81-82`） | 近/远静止（各 20） |
| B5 | 远距灯条只有 1–2 px 的偶发漏检 | 6 m 命中曾 94.4%–100%；灯条 11–13 px、1–2 px 宽；任何低阈值兜底会把角点噪声带进俯仰（`docs/round13_optimization_report.md:140-142`） | 远静止 |
| B6 | 平移重捕后运动模型需 ~1 s 重建 | 换板/重捕 45–63 次/20 s；正弦窗从 1.1→2.0→2.6 s 逐步缓解（`docs/round13_optimization_report.md:269-272,297-306`） | 平移 |
| B7 | 仿真器/训练进程稳定性（见 5） | 训练 SIGSEGV 14 次（全在 translation）；仿真器 SIGABRT 34/53 归档 run | 全部，尤其平移 |

### 3.2 已用数据排除/已回退的方向（"试过、别再投入"）

| 方向 | 数据结论 | 出处 |
|---|---|---|
| 用开火门控"提高 DPS" | **数学上不成立**：DPS = 10 × P(有控制) × P(未被 QF) × P(几何命中) × 射速/10，子弹免费、射频固定；门控只交换命中率与 DPS。社区"什么时候不该打"的经验建立在开火有代价（热量/上弹）之上，本仿真不成立 | `docs/round20_research_synthesis.md:8-16` |
| `fire_min_facing` 调参 | 四个槽位互差 90°，最正对板恒有 facing≥0.707，迟滞 0.10 最多放宽到 0.607 > 0.5，**阈值永不生效**（本简报算术复核） | `docs/round20_research_synthesis.md:15-16` |
| 放宽火控容差 / fire_stable_frames / aim_lead 0/10/25 ms | 均实测更差或同水平；默认保留严格容差、fire_stable=0、aim_lead=5 ms | `docs/round11_optimization_report.md:70-77`、`:87-93`；`docs/round12_p1p2_report.md:51` |
| 旋转整车模型相位用"板面法线" | 法线被网格安装先验压缩，等效角速度仅 0.5–1.2 rad/s（真值 2.0）→ 不可作相位观测量；改用**方位角域**拟合 | `docs/part2b_optimization_report.md:49-50,86-88`、`docs/round13_optimization_report.md:157-168` |
| 全局降阈值/低阈值兜底 | 把场地虚线/灯带配成 0.5 m 伪装甲、或吃掉相邻板正确配对；改为"ROI 内 + 即将丢跟踪时"兜底，闭环空检 21%→0.15% | `docs/round13_optimization_report.md:144-156` |
| "优先配对最近灯条" | 3 m 静止靶相邻板内侧灯条比同板还近，正面板被拆散，开火率掉到 20% | `docs/round13_optimization_report.md:130-142` |
| 灯条端点亚像素精修（方向 2） | 合成图上端点误差降 3–6 倍，但真实仿真渲染是"平顶+辉光"，50% 剖面交点系统外移 → 闭环旋转 −6 点、平移 −13~16 点，打车身翻倍；**默认关闭** | `docs/lightbar_subpixel.md:196-214` |
| 粘连灯条再分割（方向 2/检测 P0） | 6 次旋转会话均值 on 57.1% vs off 56.8%，被 QF 抽签（33–53 发）淹没；r59 出现 20 发打场地；**默认关闭** | `docs/round22_latency_detection_research.md:47-66` |
| PnP 支解联合选解（IPPE+迭代+多帧投票，方向 3） | 离线蒙特卡洛把错支率 19–22%→2–3%，但闭环旋转 59.8%→57.7%（均值）、DPS 42.8→40.3；**默认关闭** | `experiments/pose_compare/README.md:54-82` |
| 估计器鲁棒化（剔除坏样本/截尾 MAD） | 离线"有效率"39.7%→86.3%，但闭环旋转 60%+→47.2%/36.5%（保留的样本把相位带偏）；已回退 | 提交 `ca48102`（Round 21） |
| 整车模型匹配时 `confirm_frames` 2→1 | 旋转 57.3%/40.9 DPS vs 默认 58.0%/40.7，无收益，已回退 | 提交 `ca48102` |
| 空气阻力弹道（方向 5） | 仿真弹丸只受重力，开启反而打低；`solve_ballistic_drag` 保留、`RM_BALLISTIC_DRAG` 默认关 | `docs/round12_p1p2_report.md:63`、`docs/round19_course_direction_audit.md:28`、`lessons/lesson05_aiming.cpp:211-231` |
| TensorRT/OpenVINO（方向 6） | A 线处理 p50 14–18 ms，不是瓶颈；B 线位姿已在 GPU（单次 ~8.4 ms、仅 14–25% 帧触发、均值 +2.9 ms）；"pose 延迟造成 +8~10 DPS"缺乏证据 | `docs/round19_course_direction_audit.md:31,52`、`docs/round22_latency_detection_research.md:10-16` |
| 提前量偏置继续调 | 回归斜率已翻成"略过给"（−0.005…−0.013），瓶颈不在偏置 | `docs/round20_research_synthesis.md:83` |
| 云台五次多项式/MPC 平滑 | 仿真云台 2.5 rad/s 限速 slerp、无加速度约束，平滑=纯滞后 | `docs/round20_research_synthesis.md:84` |
| 提高角点精度以提升静止/平移 | 3 m 静止靶 2880 帧角点横向 0.30 px、竖直 1.88 px；该噪声已被 EMA/KF 压到门控容差内，"再提高角点精度不会带来可测收益" | `docs/round13_optimization_report.md:352-364`、`docs/round19_course_direction_audit.md:17` |

### 3.3 旋转 QF 与命中率分解（最新一次会话独立复核）

以最新旋转会话 `/home/minsu/RM/r62_rot`（2026-11-26 20:32，HEAD 配置 2.6 s 窗）逐发归因为例：

| 指标 | 数值 | 说明 |
|---|---:|---|
| 面板两次 | 143 发/79 中（55.24%，39.23 DPS）；147 发/85 中（57.82%，42.21 DPS） | `run_summary.json` |
| 逐发 terminal：Armor | 234 | `hits.jsonl` 统计（两次窗口合计） |
| Body / Environment | 25 / 20 | 板边缘/场地 |
| QueryFailure | 117 | 整发被仿真器丢弃 |
| QF 占（Armor+QF） | **33.3%** | 与 Round 22 "QF 33–36%" 一致 |
| 非 QF 几何命中 | 81%/83%（Round 22 同口径） | `docs/round22_latency_detection_research.md:31-34` |

结论：旋转项的面板命中率（55%–58%）≈ 非 QF 几何命中（81%–83%）× (1−QF 占比 27%–34%)。**瞄准链路已经接近上限**，剩余差距由仿真器 QF 抽签决定；继续在检测/预测上做小改进，其收益会被 QF 方差淹没（这也是 split-bar、subpixel 等 A/B "看起来时好时坏"的原因）。

---

## 4. 课程 7 条参考方向的完成度（Round 19 审计 + 本简报独立核对）

判定口径沿用 `docs/round19_course_direction_audit.md:7-9`：完成 / 部分 / 未做；"未做"不是错误，但答辩需说明理由。下表把审计结论与 **HEAD 之后（审计提交 6eefb41 之后）的实际进展**合并。

| # | 官方子项 | A(OpenCV) | B(hybrid) | 证据 / 审计后更新 |
|---|---|---|---|---|
| 1 | 数据集质量（修标注、补光照/距离/角度/模糊、加难例、用错误反推） | 部分 | 未做→仍空白 | A：无标注数据，用离线 734 帧扫描 + 伪配对归因替代（`docs/round19_course_direction_audit.md:13-16`、`docs/round13_optimization_report.md:46-53,146-152`）。**审计后**：仿真器自带 `--audit-capture-out`（真实场景+真值）与 `--auto-gen`（1183 位姿扫描）已验证可用（`docs/round19_dataset_capture.md:52-57`）；B **仍未重新标注/训练**（`scripts/pose_gpu_server.py:1` "No training"）。 |
| 2 | 减小角点抖动（分环定位、灯条端点精修、曝光/增益、PnP 滤波/先验） | 部分→部分（精修已试、退化） | 部分→部分 | 抖动来源已分层：横向 0.30 px / 竖直 1.88 px（`docs/round19_course_direction_audit.md:17`）；`refine_mesh`（3D 网格精修，`src/lesson04_runtime.cpp:114`）+ KF + 安装先验在用（`docs/round19_course_direction_audit.md:20`）。**审计后**：灯条端点亚像素精修已实现（`include/lightbar_refine.hpp`、`docs/lightbar_subpixel.md`），但真实仿真闭环**退化**、默认关闭（`docs/lightbar_subpixel.md:196-214`）；曝光/增益不适用（仿真无该接口）。 |
| 3 | 位姿解算（重标内参、IPPE vs 迭代法、yaw 二义性多帧选解） | 部分→部分（对照已做、无闭环收益） | 同左 | 内参由仿真给定（fx=fy=1303.675、零畸变），用 /tf 校验过，无需重标（`docs/round19_course_direction_audit.md:21`）；yaw 二义性用"重投影+法线先验+上一帧"排序（`lessons/lesson04_tracking.cpp:238-259`）。**审计后**：IPPE/迭代法/联合选解已做离线蒙特卡洛与闭环 A/B，**无收益、默认关**（`experiments/pose_compare/README.md:24-82`，提交 `4e069eb/024a6dd/6e1e56f/0c8ffd6`）。 |
| 4 | 旋转整车建模（中心/速度/半径/角度/角速度、EKF、换板关联、选板策略） | ✓（主体） | ✓（主体） | `rotation_model`：转轴/半径/ω/相位/四槽位高度；离线角速度幅值 2.02–2.12 rad/s（真值 2.00）、转轴误差 <2 cm（`docs/round19_course_direction_audit.md:24`）。**未用 EKF**：用方位角域拟合+角速度网格+截尾 LS 替代（`src/rotation_model.cpp:1-40`）；半径为单一 nominal 0.21 m（每板 8 mm 差未建模）；"过快瞄中心"未实现（仿真固定 2 rad/s 用不上）；**审计后**新增法线方位角跨度 ≥18° 判据，剔除平移靶误用整车模型（离线伪模型有效率 12.7%→1.4%，旋转 39.7% 不变，`docs/round20_research_synthesis.md:35`）。 |
| 5 | 弹道与延迟（空气阻力、全链路延迟、实测弹速/波动） | 部分 | 部分 | 二次阻力已实现、默认关（不适用，3.2）；弹速每帧取 `VisionRecvData.bullet_speed`（`lessons/lesson05_aiming.cpp:114-122`）；延迟补偿 `image_age+aim_lead+flight` + `aim_lead_bias_ms=45`（`docs/round19_course_direction_audit.md:29`）。**审计后**：延迟预算实测 70.6 ms，其中"解算→发布 9.1 ms p50 / 19.6 ms p90"未补偿（`docs/round22_latency_detection_research.md:7-9`）；T1（解算完即发布）未做。 |
| 6 | 性能与稳定（推理加速、多线程解耦、丢失重捕） | 部分 | 部分 | ROI + 远靶兜底 + spin 独立线程（`lessons/lesson02_io.cpp:161`）；TensorRT/OpenVINO 未做（避免无收益投入，3.2）；`coast` 50/100/120 + 重捕门控（`docs/round19_course_direction_audit.md:31-33`）。**审计后**：T3"预览检测移出控制路径"已落地（`8cd7f6b`），但**在 display=true 口径下不生效**（5.2）；新增训练进程 SIGSEGV 风险（5.1）。 |
| 7 | 程序结构 | ✓ | ✓ | 估计器/滤波器/运动模型/灯条精修均独立模块 + 5 个 ctest（`test/`）+ YAML 配置 + 离线归因工具（`experiments/round13/`、`experiments/pose_compare/`）（`docs/round19_course_direction_audit.md:34`）。 |

**统计（与审计一致）**：完全完成 = 方向 7、方向 4 主体、方向 2 滤波与先验、方向 5 延迟/弹速、方向 6 重捕与 coast；部分 = 方向 1、2（端点精修已试但退化）、3（对照已做无收益）、4（EKF/每板半径）、5（阻力不适用/发布段延迟未补偿）、6（推理加速/多线程）；明确未做 = **hybrid 数据/模型迭代**、TensorRT/OpenVINO。

**真正影响 DPS 的缺口**（审计结论 + 本简报）：① hybrid 数据/模型质量（分类器在斜视板上 small/large 抖动，已用关联不要求 class_id 规避，平移 +12 点，但病根未除）；② 斜视板退化解（已由距离/方位门限兜底，影响旋转有效观测率）；其余缺口对当前仿真器收益低或不适用（`docs/round19_course_direction_audit.md:42-52`）。

### 4.1 本简报的独立核对（不改代码，只读证据）

| # | 被核对的说法 | 核对方法 | 结果 |
|---|---|---|---|
| V1 | 16 次面板四项 DPS/命中率 | 解析 `assessment_verification.json` + 各 `*_scores.json`，与 `docs/dual_line_assessment.md:19-24` 对表 | **一致**（精确到 0.01 DPS；见表 2.2） |
| V2 | 16 次面板 4 次 SIGABRT、OpenCV 3/Hybrid 1 | 统计 6 个计分会话 run.json notes | **一致**（opencv_near/far/motion + hybrid_far） |
| V3 | 归档 run 的 SIGABRT 普遍性 | `submission/**/run.json` 全量统计 | **34/53** 个 run.json 带 SIGABRT 关闭备注（assessment 9/12、round11 8/12、round14 5/6、round13 5/7、round12 4/6、round16 3/5） |
| V4 | 旋转 QF 29–35% | 统计最新 `r62_rot/hits.jsonl` terminal kind | **QF/(Armor+QF)=33.3%**，与 Round 22 的 33–36% 一致 |
| V5 | 加权算法 20/20/25/35 | 读 `experiments/round11_matrix.py:20-23,40-62` 并用报告数值复算 | **一致**（2.4 五组复算） |
| V6 | 静止 9.09 Hz / 射频量化上限 | 最新静止 run：180 发 / 20.116 s = **8.95 Hz**；DPS≈89.4 ⇒ 8.94 命中/s | 与"≈9.09 Hz、已近上限"一致（Round 20 的 104 间隔统计无仓库内原始数据，属引用） |
| V7 | hybrid 权重身份 | sha256 第三讲 weights 与 `hnurmvision_edu-model/models/best.pt` | 均为 `e21b731f…`，与 16 次面板归档一致 |
| V8 | 仓库内是否存在 `models/` | `ls models` | **不存在**；GPU/CPU 权重均在仓库外同级目录，B 线现场可移植性风险属实 |
| V9 | hybrid 配置"只差一行" | grep 两个 yaml 的 motion_model/target_filter/coast 键 | **不成立**（1.3：max_error 60 vs 80、缺 sinusoid_window、coast_static 重复） |
| V10 | Round 19 审计关键结论 | 代码检索：`refine_mesh`(src/lesson04_runtime.cpp:114)、无 EKF、单一 nominal radius、每槽位高度、迭代法仅在 `pnp_joint_selection` 开关内、drag 由 `RM_BALLISTIC_DRAG` 控制、hybrid 无训练脚本 | **审计结论属实**（除方向 2/3 的"未做"已被审计后提交补做，见 4） |
| V11 | HEAD `f03332a` 的 2.6 s 正弦窗 A/B | 读仓库外可访问 run 目录（`/home/minsu/RM/r60_sin26`、`r61_sin20`、`r61_sin26`）及其冻结 tracking_config | **对账缺口**：提交信息称 2.0 s 均值 91.2 / 2.6 s 94.2；可访问证据为 2.0 s（r61_sin20）97.21%/91.53%（均值 94.4）、2.6 s（r60）94.97%/93.33%（均值 94.2）；另 r61_sin26（2.6 s）`run_summary.json ok=false`（attempt 2 训练崩溃）。**2.6 s 的收益幅度未被可访问证据支持，需重测**（5.2） |
| V12 | Round 22 T3 的收益 | 读 `git show 8cd7f6b -- src/main.cpp`（仅当 `config.display` 才计算预览检测）+ 全部 run 的 simulation.yaml | 归档/最新 run 的 `display` 全为 **true**（含 `r51_final/r60/r61/r62`），T3 在该口径下**行为等价于改前**；报告"考核默认 display=false"与仓库配置不符；Round 22 引用的 94.3%/95.4% 数值也无法在 `/home/minsu/RM/*/run_summary.json` 中定位 |
| V13 | 训练进程崩溃风险 | 扫描 `/home/minsu/RM/*/run.json` 的 attempt 失败记录 | **14 次训练 SIGSEGV（全部 translation）**，11 个 run 目录、285 次 attempt 中 17 次无效（6.0%）；含最近一次 20:31（5.1） |

---

## 5. 稳定性与工程风险

### 5.1 【新增发现】平移场景训练进程 SIGSEGV（最高优先级）

| 项 | 内容 |
|---|---|
| 现象 | 训练进程 `build/training` 在平移靶计分窗口内以 `returncode=-11`（SIGSEGV）退出；bench 将 attempt 标记 `invalid_training_crash`，分数虽已导出但该次无效 |
| 规模 | 139 个 run 目录 / 285 次 attempt：**14 次训练 SIGSEGV，全部在 translation**；17 次 attempt 无效（6.0%）；涉及 `r33_final`、`r34_opc_trans`、`r35_opc_d600`(×2)、`r36_opc_d350`(×2)、`r36_opc_d600`、`r37_final`(×2)、`r42_trans`、`r43_hyb`、`r56_trans`、`r61_sin26` |
| 最近一次 | 2026-11-26 20:31，`r61_sin26` translation_2 @18.976 s；面板仍显示 159/167（95.21%），但 `test_seconds=19.115`、attempt 无效（`/home/minsu/RM/r61_sin26/run.json`） |
| 佐证 | 该 run 的 `training.log` 末行正常（无异常打印），进程直接消失；同 run 的 simulator 也在关闭时 SIGABRT（`daedalus: tpp.c:83: __pthread_tpp_change_priority Assertion failed`），但 `r34/r36` 等训练崩溃时 simulator 返回码为 0，**训练崩溃不能全部归因于仿真器** |
| 影响 | 平移项 25 分；官方 `run_assessment.sh` 用 `--attempt-retries 0`，无效 attempt 不会自动补跑，现场两次机会可能被吃掉一次；且崩溃发生在计分窗口内（最短 0.05 s、最长 18.98 s），不是"启动失败" |
| 建议 | ① 复现并抓 core/backtrace（优先怀疑运动模型/目标滤波/线程边界：所有崩溃都在 translation，而 static/rotation 零崩溃）；② 现场流程准备"快速重启 + 第二次机会"脚本；③ 在正式提交前用 `--attempt-retries 1` 跑一轮，确认崩溃频率；④ 若无法定位，现场优先使用经过更多平移验证的二进制/配置组合 |

### 5.2 证据一致性与口径风险（验收前必须处理）

| # | 问题 | 证据 | 影响 |
|---|---|---|---|
| E1 | 归档四项矩阵落后于代码 | `submission/round13_20261125/matrix.md` 与 `round13` 报告 3/6.6/6.7 数字不一致；`submission/round14_20261126/matrix.md`、`round16_20261126/matrix.md` 标题仍写"Round 13"；round16 证据目录缺 `config.toml/simulation.yaml/provenance` | 验收官无法用归档证据复算"最终版"成绩 |
| E2 | HEAD 正弦窗 A/B 不可逐项复现 | 见 V11：提交信息 2.0 s 91.2 / 2.6 s 94.2，与可访问 run 的 94.4 / 94.2 不一致；`r61_sin26` ok=false | HEAD 改动收益幅度证据不足；但 static/rotation 已验证不受影响（r62_static 100%、r62_rot 55.2%/57.8%） |
| E3 | Round 22 T3 收益口径错位 | `display: true`（仓库配置与所有 run）；T3 仅在 `display=false` 生效（`git show 8cd7f6b -- src/main.cpp`、`src/main.cpp:254-262`） | 报告的 T3 提升不能作为已验证结论；评估脚本如沿用 `configs/simulation.yaml` 则 T3 无收益 |
| E4 | hybrid 配置与证据漂移 | 1.3；`docs/hybrid_tracking_config.md:40` 过期；Round 20 hybrid 复测未归档 | B 线的面板成绩无法按归档配置复现（且现场默认入口不会用 hybrid yaml） |
| E5 | 文档/注释口径矛盾 | `configs/lesson05_tracking.yaml:166-169` 把偏置物理来源写为"image_age 被高估/应少给"，而报告结论是"少给提前量、+45 修正"（`docs/round13_optimization_report.md:366-382`）、代码 `dt + lead_bias` 为正=多给（`lessons/lesson05_aiming.cpp:125-129`）；README 环境要求（`README.md:178-182`）未列 hybrid 的 Python/torch/ultralytics/CUDA 依赖 | 答辩容易被追问；现场按注释理解可能调反 |
| E6 | 原始二进制/构建可追溯性 | A02：旧 Daedalus 原件未找到（`docs/course_acceptance_checklist.md:27`）；当前 `build/training` 构建于 20:23、HEAD 20:33（仅 yaml 改动），最终二进制哈希未归档 | 现场无法证明"成绩来自哪一份二进制" |
| E7 | 分发/现场打包 | 权重、ONNX 在仓库外同级目录（`../week3/...`、`../hnurmvision_edu-model/models/...`）；`models/` 不存在 | B 线换机/现场目录结构不同即启动失败 |

### 5.3 其他风险

| # | 风险 | 证据 | 等级 | 建议 |
|---|---|---|---|---|
| R1 | 仿真器关闭 SIGABRT（`malloc(): unaligned tcache chunk` / pthread 断言） | `docs/course_acceptance_checklist.md:28` A03；34/53 归档 run.json；16 次面板 4/6 | 中（关闭时发生、分数已导出） | 保留"先导出再关窗"流程；不要把它和训练崩溃混为一谈 |
| R2 | QF 抽签（旋转） | 24%–36%（3.3）；面板命中 53.8%–76.3% 摆动 | 中（不可控） | 报告用"几何命中率 + QF 占比"解释面板波动，别用单次最好值宣传 |
| R3 | 会话方差（远静止/旋转） | 远静止 OpenCV 76.49/90.97（Δ14.5）、Hybrid 67.11/84.43（Δ17.3）（`docs/course_acceptance_checklist.md:30-31` A05/A06）；旋转 DPS 跨 5 会话 28.3–42.2（`docs/round13_optimization_report.md:189`） | 中 | 正式报告只认"2 次取高 + 现场 P90"；本地报告附均值与样本量 |
| R4 | 场景串槽（F6 选靶失败） | 旋转窗口实际打静止靶 → 面板/trace 假 99%、DPS 90；已排除 2 个假会话（`docs/round13_optimization_report.md:393-397`）；A01（`docs/course_acceptance_checklist.md:26`） | 中 | 每次 run 必须过 `selected` 槽位校验并归档 trace；现场盯 F6 反馈 |
| R5 | hybrid 运行时依赖 | 1.3、V8；GPU 缺失直接报错（`scripts/pose_gpu_server.py:50-53`）；CPU 回退 11.8 fps/85 ms 每帧（`docs/round12_p1p2_report.md:97-101`） | 高（若选 B 线正式计分） | 正式计分用 A 线；B 线只演示并准备录屏/离线证据 |
| R6 | 开火许可/窗口口径 | 仓库 `allow_fire:false`，bench 临时置 true（`experiments/bench.py:360-365`）；`display:true` | 低 | 现场确认监考方允许开火；统一 display 口径（见 E3） |
| R7 | 并发/环境变量污染 | 全局 flock（`experiments/notes/README.md:104`）；bench 清洗 `RM_*/DAEDALUS_*/TRAINING_*` 环境变量（`experiments/bench.py:385-390`） | 低 | 现场只跑一个闭环会话 |

---

## 6. 给验收官的报告提纲建议与仍需解决的问题优先级

### 6.1 验收报告提纲（建议 8 章）

| 章节 | 内容 | 直接可引用的数据/出处 |
|---|---|---|
| 1. 交付范围与两条线 | A/B 定义、共享后端、默认启动方式、依赖清单 | 1.1；`scripts/run_realtime.sh:9,47-121`；`docs/dual_line_assessment.md:10` |
| 2. 考核规则与本地协议 | 四项、2×20 s 取高、20/20/25/35、P90 归一化、本地演练距离/速度 | 2.1；`总结与考核.md:113-166`；`experiments/run_assessment.sh:15,25-33` |
| 3. 四项主表 | 每项 2 次 DPS/命中率、best/mean、样本量、证据路径；历史 16 次面板对照 | 2.2/2.3；`submission/assessment_20261124_irK8Rd/`、`submission/round11..16/`、`docs/round13_optimization_report.md` |
| 4. 逐项技术归因 | 近/远/平移/旋转各自瓶颈与改进因果链（含 QF 分解、射频上限） | 3.1/3.3；`docs/round13_optimization_report.md:35-224`、`docs/round20_research_synthesis.md` |
| 5. 7 条参考方向完成度 | 完成/部分/未做 + "为什么不做/不适用"的负结果 | 4；`docs/round19_course_direction_audit.md`、`docs/lightbar_subpixel.md 6.1`、`experiments/pose_compare/README.md` |
| 6. 稳定性与风险 | 训练 SIGSEGV、仿真器 SIGABRT、QF 抽签、会话方差、串槽、hybrid 依赖、证据一致性 | 5；本简报 V11–V13 |
| 7. 现场执行方案 | 配置冻结、启动命令、预热、两次机会利用、槽位/导出/录屏校验 | 6.5 |
| 8. 未解决问题与答辩索引 | 带优先级的遗留项 + 答辩三组证据 | 6.2/6.3/6.4 |

### 6.2 仍需解决的问题（按验收影响排序）

| 优先级 | 问题 | 为什么必须解决 | 建议动作 |
|---|---|---|---|
| **P0-1** | 平移场景训练 SIGSEGV | 直接吃掉 25 分项的两次机会；最近一次在最终 A/B 内发生 | 复现 + core/backtrace；定位后修或准备现场重启流程；用 `--attempt-retries 1` 重测 |
| **P0-2** | 用最终二进制重建四项证据包 | 现有归档矩阵与 HEAD 代码不一致，验收官无法复算最终成绩 | 按 `experiments/run_assessment.sh` 跑 opencv（必要时 hybrid）四项 2×20 s，新目录归档 + SHA256SUMS + 配置哈希 |
| **P0-3** | 冻结现场配置与口径 | display/hybrid yaml/allow_fire/权重路径任一不同都会改变成绩或导致启动失败 | 生成 `submission/final/`：simulation.yaml + tracking yaml（A 线）+ 二进制哈希 + 权重哈希 + 启动命令 + 现场检查清单 |
| **P1-4** | hybrid 远静止与 hybrid 配置同步 | A06 未闭环；hybrid yaml 落后 opencv（2.6 s/80 mm）会导致 B 线平移成绩不可比 | 先决定 B 线是否参与正式计分；若参与，同步 max_error 80 与 sinusoid_window_ms 2600 后复测四项；若不参与，答辩只引用历史数据并注明口径 |
| **P1-5** | 旋转 QF 上限的解释材料 | 面板 55–61% 低于几何命中 81–84%，容易被误判为"瞄准差" | 报告固定放"发射分类表 + QF 占比 + 几何命中率"，并说明不改仿真器物理 |
| **P1-6** | T3/正弦窗两项"新改动"的结论对账 | 当前证据不支持其收益幅度（V11/V12），若写入报告会被质疑 | 要么重跑同协议 A/B（两配置各 ≥2 次，槽位校验），要么在报告中降级为"实验性/未采纳" |
| **P2-7** | 灯条亚像素/粘连再分割/PnP 联合选解的收尾 | 均已实现但负结果，代码留着是"试过什么"的证据 | 答辩用负结果说明取舍；不要在现场开这些开关 |
| **P2-8** | 文档一致性清理 | E4/E5 的过期描述会误导现场操作 | 更新 `docs/hybrid_tracking_config.md`、README 环境依赖、`aim_lead_bias` 注释；给 `submission/round14/16` 的 matrix.md 改标题并标注"快照非最终" |
| **P2-9** | 方向 4/1 的长期缺口（EKF、每板半径、hybrid 数据迭代） | 对当前仿真器收益低，但属于答辩"下一步"素材 | 报告"未做/不适用"理由 + 仿真器 `--audit-capture-out` 通道已验证可用的后续方案 |

### 6.3 最需要写进最终验收报告的三条结论

1. **四项能力已从"基线 62–63 加权代理"提升到"72.9 加权代理"，且提升是结构性的**：近/远静止 100% 命中、≈90–92 DPS（射频上限的 90%–92%）；平移从 4.5 m/52%–56% 提升到 92%–98% 命中、83–88 DPS；旋转从 28%–29% 命中/22 DPS 提升到 55%–61%/42–46 DPS。旋转剩余差距由仿真器 QueryFailure 决定（占发射 24%–36%，面板上限 63–71%），不是瞄准链路的技术缺陷。
2. **两条线的正确用法是"OpenCV 计分、Hybrid 答辩"**：两线共享 PnP/跟踪/瞄准链路，只换检测前端；A 线无 GPU/权重/同级目录依赖、四项历史最好值均不低于 B 线；B 线的不可替代价值是"网络判数字 + 实测颜色合成"的编号稳定性证据链（及其在光照/局部暗化硬例上的可复现实验）。若现场必须用 B 线，需先补齐 CUDA/权重/配置三项现场核验。
3. **验收前必须完成的两件事是"重建证据"和"排除平移崩溃"**：当前 `submission/` 四项矩阵不是最终代码的产物（E1），HEAD/round22 两项最新改动的收益证据无法逐项复现（E2/E3）；同时平移场景训练进程存在 14 次 SIGSEGV 记录（最近一次 2026-11-26 20:31，发生在最终 A/B 内），会直接消耗官方两次机会。建议在正式提交前用**冻结二进制 + 冻结配置**重跑官方四项并把证据、退出码、配置哈希、槽位校验记录一并归档。

### 6.4 答辩/自由演示映射（可直接引用）

- 三组证据（验收清单建议，`docs/course_acceptance_checklist.md:51`）：① 相机断流后旧/新帧时间戳对比（A04）；② Hybrid 同帧"编号未确认 vs 误分类"的区别（A08/A09）；③ 用原始面板复算某一项并说明距正式分还差同场 P90。
- 负结果答辩素材：旋转板法线相位不可信 → 方位角域拟合；灯条亚像素在仿真上退化；IPPE/迭代法对照无闭环收益；门控对 DPS 无效的数学推导（`docs/round20_research_synthesis.md:8-16`）。
- 自由演示建议：Hybrid 线在"整体暗化/局部暗化/背景灯"硬例上的编号结果（`docs/round12_p1p2_report.md:83-95`、`docs/dual_line_assessment.md:49-61`）比面板 DPS 更能体现神经网络价值。

### 6.5 现场执行清单（建议直接贴进报告附录）

1. **启动前**：冻结配置（A 线：`configs/lesson05_tracking.yaml` + `configs/simulation.yaml`）；确认 `allow_fire` 由监考配置决定；确认 `build/training` 就位并记录 SHA-256；确认仿真器可启动。
2. **启动**：`bash scripts/run_realtime.sh --mode opencv --fire`（B 线加 `--mode hybrid` 且**显式** `--tracking configs/lesson05_tracking_hybrid.yaml`；只选一条线计分）。
3. **每项**：静止近 → 静止远 → 平移；按监考顺序，每项 2 次；每次开始前清分、开始后不碰键盘/云台/参数；用面板计时与导出。
4. **每次 attempt 后**：核对槽位（目标类型/槽位、是否串槽）、保存面板截图与 F9 导出、记录退出码。
5. **崩溃处理**：训练进程崩溃→立即重启并利用第二次机会（规则允许）；仿真器关闭 SIGABRT 不影响已导出分数，但需记录。
6. **收尾**：导出四项面板原始数据 + 录屏（可选）+ 配置文件哈希，按 `experiments/notes/README.md` 的统一口径归档。

---

## 附录 A 关键证据与哈希索引

| 文件 | SHA-256 / 说明 |
|---|---|
| `build/training`（2026-11-26 20:23） | `157830322f8d268000d01e33ce1dd4e081ab59e8b4e8725810f0f8411b7f97d1` |
| `configs/lesson05_tracking.yaml` | `255e451571cd4bb823b3e488d3f116cbb83d74b4c76286e3a722b93ff9f02a78` |
| `configs/lesson05_tracking_hybrid.yaml` | `34ffa681b64119bb93a9a875819b0ce1a7e7f0277226ba799d8826953dc9b55a` |
| `configs/simulation.yaml` | `5f206289283e62020d2c4ae5e75b22e4349f386316f012ab15d7adf656effafb` |
| 16 次面板训练程序 | 818f0cc7…（`assessment_verification.json`）；Hybrid 权重 `e21b731f…`；仿真器 `8a83c8cb…` |
| 16 次面板逐次分数 | `submission/assessment_20261124_irK8Rd/{opencv,hybrid}_{near,far,motion}/*_scores.json` |
| 最新可访问 run（仓库外） | `/home/minsu/RM/r62_static`、`r62_rot`、`r60_sin26`、`r61_sin20`、`r61_sin26`（run.json/run_summary.json/logs） |
| 历史归档矩阵 | `submission/round11..round16/`（注意 round14/16 的 matrix.md 标题仍为"Round 13"） |

## 附录 B 本次分析使用的只读命令（可复现）

```bash
# 1) 归档 run 的 SIGABRT 统计
grep -rl SIGABRT submission --include=run.json | wc -l

# 2) 16 次面板逐次精确值
python3 - <<'PY'
import json, glob
for f in sorted(glob.glob('submission/assessment_20261124_irK8Rd/*/*_scores.json')):
    j = json.load(open(f))
    for t in j['targets']:
        if t['test_seconds'] > 0:
            print(f, t['shots'], t['hits'], t['accuracy_percent'], t['dps'])
PY

# 3) 旋转逐发 terminal 分类（最新会话）
python3 - <<'PY'
import collections, json
c = collections.Counter()
for line in open('/home/minsu/RM/r62_rot/hits.jsonl'):
    try:
        j = json.loads(line)
    except Exception:
        continue
    if j.get('kind'):
        c[j['kind']] += 1
print(c)
PY

# 4) 训练崩溃扫描
python3 - <<'PY'
import glob, json
bad = []
for p in glob.glob('/home/minsu/RM/*/run.json'):
    j = json.load(open(p))
    for a in j.get('attempts', []):
        for role, info in (a.get('failures') or []):
            if role == 'training' and info.get('returncode') == -11:
                bad.append((p, a['scene'], a['attempt'], info.get('at')))
print(len(bad))
for x in bad:
    print(x)
PY
```

## 附录 C 术语

| 术语 | 含义 |
|---|---|
| A 线 / B 线 | OpenCV 传统视觉线 / Hybrid 神经网络线 |
| QF | QueryFailure：仿真器 swept 命中查询失败，整发不计伤害 |
| 非 QF 几何命中 | 排除 QF 后，弹道确实穿过正对板的发射比例（GT 回放） |
| 加权代理 | `0.20·D_near+0.20·D_far+0.25·D_trans+0.35·D_rot`，单位 DPS，**不是**正式分 |
| 正式分 | `Σ w_i·min(DPS_i/DPS_ref,i,1)`，`DPS_ref,i` 为现场同场考生第 90 百分位 |
| attempt | 一次 20 s 计分窗口；每项 2 次取高 |
