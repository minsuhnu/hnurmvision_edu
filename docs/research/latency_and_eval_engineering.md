# 实时性、延迟补偿、标定与统计评测工程调研

> 主题：从「图像曝光」到「弹丸命中」的时间轴治理（时间戳语义、延迟预算、提前量标定），以及把 ±2 DPS 变成可判定结论的统计评测工程。
> 约束：本轮只做调研与只读审计，未改任何代码/配置；文中接口路径均来自只读检查。无法从仓库或文献核实处标「待验证」。

## 0. 三条硬结论

1. **主要矛盾不是"再省几毫秒"，而是"时间轴不可观测"**。configs/lesson05_tracking.yaml 里 aim_lead_bias_ms=45 一个常数同时吸收了机制完全不同的两段：「图像 header 时间戳比真实曝光晚（渲染+回读+传输）」与「解算完成→DDS 发布 9.1 ms p50」。任何降低其中一段的改动都会让总提前量过给——docs/round22_latency_detection_research.md 已明确预警"W3 落地后必须把 45 改成 37/30"。正确顺序是**先逐帧可观测、再分开补偿**。
2. **+2 DPS 在现行 2×20 s、best-of-2 口径下不可判定**。按仓库 A/B 记录反推的尝试级标准差 σ≈1.2（静止）/3.9（平移）/4.4（旋转）DPS，该口径的最小可检测效应约 3.4/10.9/12.3 DPS。要判 +2 DPS，旋转项需约 76 attempts/臂（≈25 min 净射，含会话开销估计 1–2 h，待验证）。评测工程是本主题性价比最高的一项。
3. **IPC 零拷贝与空气阻力都是负结果**。UDS 传 4.9 MB 实测仅 0.4 ms、JPEG 编解码 14.9 ms（docs/round22_latency_detection_research.md）；仿真器 [projectile.aerodynamics] enabled=false、linear_damping=0、弹速恒 25 m/s（simulation/simulator/config.toml），二次阻力求解在本仿真器上是纯空转。

**口径更正（待核实）**：任务书写"1600×900、f=1303.675"；仓库 configs/simulation.yaml 的 camera_matrix 是 cx=720、cy=540，即 **1440×1080**，且 f=1303.675 恰等于 540/tan(22.5°)（simulation/simulator/config.toml 中渲染 vfov=45°）。本文按 1440×1080 计算，像素量结论请以该口径复核。

## 1. 现状审计（只读）

| 环节 | 实测/代码证据 | 缺口 |
|---|---|---|
| 曝光→图像时间戳 | 仿真器在快照生成时刻取时钟写入 header（simulation/simulator/src/ros2/capture.rs:122-131），语义是"采集完成"，晚于曝光 | 无曝光中点语义，无显式偏移量 |
| 时间戳→read | 回调把 ROS header stamp 映射到 steady_clock（lessons/lesson02_io.cpp:80-104）；round22 实测 34.3 ms | 该 34.3 ms 目前靠 +45 ms 常数间接吸收 |
| read→解算 | read() 内 cv::cvtColor(rgb8→bgr8)（lessons/lesson02_io.cpp:277-285），round22 实测 27.2 ms | RGB→BGR 转换在主线程热路径上，约 1–2 ms 可移走 |
| 解算→发布 | 完成驱动发布 wait_latest()（include/realtime_processor.hpp、src/main.cpp:301-385），p50 9.1 ms／p90 19.6 ms | **该段未进入提前量**；input.timestamp 是解算输入时刻 |
| 发布→击发 | 仿真云台收到指令同帧吸附（docs/part2a_optimization_report.md:140） | 执行延迟≈0，但真机不成立 |
| 埋点可用性 | timing.jsonl 写入在 if (config.display) 内（src/main.cpp:464-471） | 考核默认 display=false → **无延迟数据**（docs/fix_ab_results_20261127.md §8c 已记录） |
| 时间对齐容错 | pose_at() 边界 30 ms、跨度>100 ms 返回空（include/pose_history.hpp），空则整帧丢弃（lessons/lesson02_io.cpp:232-233） | 对齐误差直接表现为丢帧/DPS 损失，属 fail-closed 但无计数 |

## 2. 技术清单表

| # | 技术（原理一句话） | 文献/仓库 | 本项目落地接口 | 预期收益（项/幅度） | 成本(人时) | 风险与仿真器适配 | 验证方法（A/B） |
|---|---|---|---|---|---|---|---|
| R1 | 延迟预算四段分解埋点：曝光→read→解算→发布→击发，逐帧落 JSONL | [Orbbec 延迟诊断字段](https://orbbec.github.io/OrbbecSDK_ROS1/zh/source/camera_devices/6_benchmark/diagnostic_tools.html) | src/main.cpp:464（移出 display 分支）、src/realtime_processor.cpp:211,301（已有 processed_at/completed_at）、experiments/round12_latency.py | 四项 0（enabler，无它则后续全不可测） | 1–2 | 低；日志 I/O 可能挡热路径，需环形缓冲+独立写线程 | 帧数一致性与 measure_topics.py 交叉；改动前后 processing_ms 分位不变 |
| R2 | 时间戳语义显式化＋曝光偏移标定：把 +45 ms 拆成"采集偏移"与"发布残差"，逐帧用实测值 | [V4L2 时间戳/曝光起始语义](https://lore.kernel.org/all/1393152034-21336-1-git-send-email-sakari.ailus@iki.fi/t/) | lessons/lesson02_io.cpp:83-96（新增 frame_offset_ms）、lessons/lesson05_aiming.cpp:125-136、configs/lesson05_tracking.yaml:214 | 静止 0；平移/旋转 +0~2（降方差，待验证） | 8–12 | 中；仿真器打点只能只读→靠外部标定；常数易过拟合单机单会话 | 同 session 内交替 bias=45（现状）vs 34+9（拆分）vs 0，配对检验；回归斜率法交叉验证 |
| R3 | 图像↔云台反馈时间对齐标定：快扫时图像内板心速度与 IMU 角速度互相关求时滞 | [Kalibr 相机-IMU 标定](https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration) | include/pose_history.hpp、lessons/lesson02_io.cpp:232、src/lesson04_runtime.cpp:744（imu*camera_to_gimbal） | 平移/旋转 +1~3（待验证；云台运动帧） | 4–8 | 中；只用运动帧，静止场景不可辨；需足够快扫样本 | 同 bag 离线回放，时滞扫描 −20~+20 ms，比较重投影/命中残差 |
| R4 | 发布残差补偿：在真正 write() 前用实测发布延迟重算提前量（而非解算时刻算完即发） | [RMVL 提前量 K·t+B 分解](https://cv-rmvl.github.io/docs/2.2.0/d0/da1/tutorial_extra_gyro_predictor.html) | src/main.cpp:334-351、Command（include/types.hpp）加 solve_time、lessons/lesson05_aiming.cpp:144-260 重算 | 平移 +0.5~2；旋转 +0.5~1（待验证） | 3–4 | 中；过给风险实测存在（part2a:25 ms 比 5 ms 差）；需按 p50 而非 max 补 | RM_PUBLISH_LEAD_MS 扫 0/5/10/15，每档配对 ≥8 会话 |
| R5 | 闭环提前量标定：回归斜率法（残差 vs 目标速度）＋扰动扫描法（bias 扫描拟合命中率抛物线） | [RMVL 调参法](https://cv-rmvl.github.io/docs/2.2.0/d0/da1/tutorial_extra_gyro_predictor.html)、[求解轨迹](https://github.com/CodeAlanqian/SolveTrajectory) | 新增 experiments/calib_lead.py；数据源 aim.jsonl、仿真 TRAINING_HIT_LOG（simulation/simulator/src/ballistics.rs） | 四项 0~+2（主要是可移植性/防过给） | 8–12 | 低（纯离线）；但需真值弹着点日志，会话间漂移要分层 | 395 发式回归（仓库已做过一次：斜率 0.0473→0.0056，见 docs/acceptance_examiner_brief.md:48、docs/round19_course_direction_audit.md:29）＋6 档扫描 logistic 峰值 |
| R6 | 配对统计门禁：会话内交替 A/B＋Wilcoxon 符号秩＋分层自助法；预注册 n 与 MDE | [SciPy wilcoxon](https://docs.scipy.org/doc/scipy/reference/generated/scipy.stats.wilcoxon.html)、[样本量/MDE](https://www.evanmiller.org/ab-testing/sample-size.html) | scripts/run_final_acceptance_20261127.sh（ATTEMPTS/--lock）、新增 experiments/paired_ab.py | 0 DPS，但决定"是否误发/误拒" | 10–16 | 低；需会话隔离与顺序配平；旧数据可回放验证 | 用 docs/fix_ab_results_20261127.md 历史臂回放，检查脚本能否复现"armC 旋转 −5.9 属噪声"的结论 |
| R7 | 无 GPU 延迟夹具：ctest 合成帧＋bag 回放＋外部双时钟探针＋方波相位真值 | [ROS QoS](https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html) | test/realtime_processor_publish_test.cpp、experiments/replay_detection.cpp、submission/tools/measure_topics.py | 0（enabler，验证成本从"跑仿真器"降到秒级） | 6–10 | 低；合成帧需含 1440×1080 真实拷贝成本 | 与闭环测量结果对齐（差<1 ms）方可信 |
| R8 | 实时调度：CPU 亲和/cpuset、处理线程 SCHED_FIFO、latest-value 无锁双缓冲（seqlock） | [SPSC 无锁队列](https://github.com/rigtorp/SPSCQueue)、[Android SCHED_FIFO 实践](https://source.android.com/docs/core/audio/latency/contrib) | include/realtime_processor.hpp（pending_/completed_ 现为 mutex+CV）、scripts/run_realtime.sh（taskset/chrt） | 旋转 0~+1（p99 抖动↓，待验证） | 3–5 | **高**；不隔离核的 FIFO 会饿死 Bevy/DDS 线程导致掉帧，风险大于收益 | 先测 processing_ms p99 与 overwritten_；只对处理线程做 SCHED_FIFO:50＋cpuset 隔离，A/B 各 4 会话 |
| R9 | 弹道契约测试：以仿真 acceleration()+RK4（ballistics.rs:672-826）为黄金参考，断言本项目解算 <1 mm；并校验 RM_BALLISTIC_DRAG 与 sim aero.enabled 一致 | [单方向阻力模型](https://github.com/REALGSY/RV_Algorithm) | lessons/lesson05_aiming.cpp:211-231、include/ballistics.hpp、test/lesson05_aiming_test.cpp | 0（防 silent mismatch） | 2–3 | 低；仅当有人打开 sim 气动时才有物理差异（见 §4） | ctest 断言 + 启动时打印 sim 配置校验值；不满足即 refuse-to-run |
| R10 | 弹速波动处理与 u8 快路径：弹速 EMA＋越界丢弃；预处理改送 u8 由服务端归一化 | [rm_vision 架构](https://github.com/chenjunnn/rm_vision) | lessons/lesson02_io.cpp:301（bullet_speed）、src/pose_inference.cpp:38-41、scripts/pose_gpu_server.py:88-100 | 仿真 0（弹速恒定）；真机待验证 | 3–4 | 低；改协议需双端同步升级 | 同 bag 回放比较 blob 构建耗时；EMA 用真机弹速日志验证 |

## 3. 关键公式与伪代码

**（1）延迟预算分解（逐帧可观测）**

    T_total(i) = T_exp→stamp + T_stamp→read + T_read→solve + T_solve→write + T_write→launch + T_flight
    lead_i = (t_write − t_exp_i) + T_launch + T_flight

当前实现只用了 image_age = now_solve − t_stamp 加两个常数，T_solve→write 与 T_stamp→exp 都被藏进 +45 ms。

**（2）曝光中点时间戳（替换隐藏常数）**

    t_exp_steady = to_steady(header_stamp) + frame_offset_s   // frame_offset<0 表示 stamp 晚于曝光
    image_age    = now - t_exp_steady                          // 显式、可记录、可标定
    dt           = max(0, image_age + t_pub_p50 + t_act)       // 不再使用 aim_lead_bias

fail-closed 仍用原始 image_age∈(−5 ms, 500 ms) 判据（保留 lessons/lesson05_aiming.cpp:130-136 语义）。

**（3）命中点迭代（与仿真器一致的"重力+匀速目标"模型）**

    t_f = 0
    for k in 1..5:
        p_hit = target.position_at(dt + t_f)          // 旋转靶用 slot_center(from_anchor)
        d     = |p_hit - muzzle|
        t_f   = d / v0                                 // 无阻力精确飞行时间
    theta = atan2( (v0^2 - sqrt(v0^4 - g*(g*d^2 + 2*z*v0^2))) / (g*d) , 1 )   // 低伸解
    pitch_cmd = 25deg - theta                          // 相机/枪口 25° 安装角

无阻力解析式与仿真 projectile.rs:133 的 vel = dir * speed + 纯重力完全一致，因此本仿真器上**不需要** RK4。

**（4）二次阻力（只做移植/契约，默认关）**

    k = 0.5*rho*Cd*A/m ; a(v) = g_vec - k*|v|*v
    RK4 步长 1 ms，|p|>=d 终止，二分求低伸角

与 sim ballistics.rs:672-674 的 acceleration() 同构，可作黄金参考。

**（5）回归斜率法（提前量标定）**

    δ_i = 弹着点在目标运动方向上的残差（m）;  v_i = 命中时刻目标速度（m/s）
    δ_i = a + b*v_i  →  b_hat = Σ(δ_i-δ̄)(v_i-v̄) / Σ(v_i-v̄)^2 ,  b_hat ≈ 总时间偏差(s)
    CI：对 (δ_i,v_i) 配对重采样 1e4 次取 b_hat 的 2.5%/97.5% 分位

**（6）扰动扫描法（闭环，无需真值）**

    p_hit(b) = logistic(β0 + β1*b + β2*b²)  →  b* = −β1/(2β2)
    b 取 −40…+80 ms 六档、每档 ≥100 发，b* 的 CI 用自助法

**（7）样本量与 MDE**

    非配对：n_arm  = 2σ²(z_{1-α/2}+z_{1-β})² / Δ²      (α=.05,1-β=.8 → (2.80)²=7.85)
    配对：  n_pair = 2σ²(1-ρ)(…)/Δ²                    (ρ=会话内两臂相关)
    MDE(n attempts/臂) = 2.80·σ·sqrt(2/n) → n=2：2.80σ；n=1：3.96σ
    best-of-2：E[max]=μ+0.564σ, SD=0.826σ, 有效 n≈1.2 个 attempt

**（8）DPS 分解（用于方差归因）**

    DPS ≈ 100 × r_fire × p_hit        // 10 Hz × 10 伤害，上限 100

用仓库数字反推：静止 90.89/100% → r_fire≈0.909；旋转 48.18/62.6% → r_fire≈0.770（推算，非实测）。因此"+2 DPS"等价于"命中率+2 pt"或"开火占比+2 pt"。

## 4. "不值得做"清单（明确否决）

1. **把 UDS 换成共享内存零拷贝 / 传 JPEG**。实测 4.9 MB UDS 往返仅 0.4 ms，JPEG 编解码 14.9 ms（docs/round22_latency_detection_research.md §0-3）；ROS2 intra-process 零拷贝只在同进程组合节点时成立（[ROS2 文档](https://docs.ros.org/en/humble/Tutorials/Demos/Intra-Process-Communication.html)），而仿真器是独立进程，只能走 DDS/SHM，configs/fastdds_local.xml 的 64 MB SHM 段＋SensorDataQoS().keep_last(1) 已是正确配置。
2. **在本仿真器上做空气阻力**。enabled=false、linear_damping=0、弹速恒定；即便打开，6 m 处弹道差异仅 1.8–3.7 cm（Cd=0.225/0.47，量级估算），且现有 RM_BALLISTIC_DRAG 开关已覆盖移植需求。收益 0，只保留 R9 契约测试。
3. **靠提高相机/发布频率提 DPS**。静止项命中率已 100%、DPS 90.9 的缺口来自"无检出帧"而非采样率；上限由 10 Hz×10 伤害决定（100 DPS）。
4. **用单次 2×20 s、best-of-2 的 A/B 判定 ±2 DPS**。该口径 MDE≈3.4/10.9/12.3 DPS（静/平/旋），任何 ±2 DPS 结论都是抽签；必须换成配对设计或增加会话数。
5. **PTP/gPTP/硬件触发同步**。单机单 OS 时钟，收益为 0；真实相机链路才需要。
6. **不做核隔离就直接给全线程 SCHED_FIFO**。会与 Bevy 渲染/DDS 线程争抢，掉帧风险大于抖动收益（FIFO 只应用于高优先级小线程，[参考](https://source.android.com/docs/core/audio/latency/contrib)）。

## 5. 优先级排序

- **P0（本周，合计约 20–30 人时）**：R1 埋点分解 → R6 统计门禁 → R2 时间戳语义与 +45 拆分。理由：没有 R1/R6，后面所有"收益"都无法判定；R2 是唯一同时影响物理精度与可移植性的时间轴改动。
- **P1（下一轮）**：R3 图像↔反馈对齐（对运动帧收益最可能真实）→ R4 发布残差 → R5 闭环提前量标定 → R7 无 GPU 夹具 → R9 弹道契约。
- **P2（观察）**：R8 调度（先测 p99 与 overwritten_，有证据再动）→ R10 u8 快路径/弹速 EMA（移植期再做）。
- **执行顺序铁律**：先"测"后"调"；每次只动一段延迟；动了哪段就把对应的补偿项同轮 A/B，禁止"省了 8 ms 但 bias 仍 45 ms"。

## 6. 三个最强开源实现拆解

**① RMVL rm::GyroPredictor（[理论](https://cv-rmvl.github.io/docs/2.2.0/d0/da1/tutorial_extra_gyro_predictor.html)／[API](https://cv-rmvl.github.io/docs/2.4.0/d4/d7b/classrm_1_1GyroPredictor.html)）**：把提前量拆成静态响应 B（通信延迟，时间量）、动态响应 K·t（与飞行时间成正比，无量纲）、射击延迟 Bs（仅旋转分量）三项，并给出可执行调参法：先置 K=0 调 B 至"目标不再滞后"，再调 K 打平移目标，最后用 Bs 修射击延迟。**可抄**：本项目应把 image_age + aim_lead + flight 也显式拆成三系数，而不是一个 +45。**局限**：B 的定义是通信延迟，不区分"曝光偏移"与"发布时间残差"。

**② chenjunnn/rm_vision + rm_auto_aim（[主仓](https://github.com/chenjunnn/rm_vision)／[自瞄模块](https://github.com/chenjunnn/rm_auto_aim)）**：检测节点只输出相机系三维位置，跟踪/预测节点统一变换到惯性系再入跟踪器，接口用自定义 msg 解耦。**可抄**：目标状态与命令之间保持"时间戳随消息走"的契约（我们的 VisionSendData.header 也应带解算时刻，便于离线核账）。**局限**：工程重心在算法分层，对延迟预算与统计评测几乎不设门禁。

**③ TUP-Vision-2023-Based（[仓库](https://github.com/tup-robomaster/TUP-Vision-2023-Based)）**：README 开发日志里有一条可直接复用的实测——把图像订阅者 QoS depth 设为 1 修复了约 0.5 ms 的图像传输延迟；并用 delay_small/delay_big 两个时间参数做能量机关的前瞻补偿；命中率评估用 55 发 50 中（90.1%）这种小样本表格。**可抄**：QoS depth=1（我们已具备）与"把延迟补偿写成具名参数"的做法。**局限**：小样本命中率无置信区间。

## 7. 定量结论

### 7.1 单次 A/B 要多少 attempts 才能区分 +2 DPS

σ 由 docs/fix_ab_results_20261127.md 中同臂两次 attempt 的差值反推：σ=sqrt(mean(d²)/2)（§4/§5/§6/§8 原始记录），Δ=2 DPS，α=0.05、power=0.8。旋转项 σ 点估计在 2.1–3.1（矩估计）到 6.4（最差会话）之间，表中取保守值 4.4；若真值 3 则 n≈38/臂：

| 场景 | 观测 σ（DPS） | 非配对 attempts/臂 | 配对 attempts/臂（ρ=0.5） | 净射时间/臂 | 现有口径 MDE |
|---|---:|---:|---:|---:|---:|
| 静止 3 m | 1.2 | 6 | 3 | 2 min | 3.4 |
| 平移 4.5 m | 3.9 | 60 | 30 | 20 min | 10.9 |
| 旋转 4.5 m | 4.4 | 76 | 38 | 25 min | 12.3 |

含会话重启/录屏/校验的墙钟时间**待验证**（按验收脚本一次四项 2×20 s 会话的实际耗时补填）。结论：**+2 DPS 在静止项可判（≈6 attempts/臂＝3 sessions/臂），平移/旋转项必须用配对设计（≈30–38 attempts/臂≈15–19 sessions/臂，会话内交替 A/B），否则不可判**。先做会话级/射弹级方差分解：若 σ 主要来自会话抽签，加长尝试无效，只能加会话数。

### 7.2 不依赖 GPU 的延迟测量方案

1. **ctest 合成帧夹具**（无仿真器/无 GPU）：扩展现有 test/realtime_processor_publish_test.cpp，灌 1 万张 1440×1080 黑帧（保留真实拷贝与 cvtColor 成本），断言 wait_latest() 唤醒延迟 p99 < 5 ms；每次 CI 秒级完成。
2. **bag 回放**（CPU 检测）：RM_DETECTOR=opencv、display=false 播放 /image_raw bag，用 experiments/round12_latency.py 从 timing.jsonl 取 capture_age_ms/processing_ms/result_age_ms 分位；前提是 R1 已把日志移出 display 分支。
3. **外部双时钟探针**：扩展 submission/tools/measure_topics.py，分别记 monotonic 到达时刻、header.stamp、node.now()，分离"传输年龄"与"处理耗时"，并与 ros2 topic delay 交叉验证（注意别混用 wall clock 与 monotonic）。
4. **曝光相位真值法**：用已知频率方波调制靶灯亮度（20–50 Hz），视觉端检测亮灭跳变帧，与方波相位差即 frame_offset 真值，精度≈半周期（50 Hz→±10 ms）；需要仿真器支持灯条调制（**待验证/需改动仿真器**）。无仿真器改动时的替代：用仿真真值日志（experiments/gt_logger.py 一类）对运动目标做"视觉位置 vs 真值时间轴"互相关，等价于 §3(5) 回归斜率法。

## 8. 参考链接

- RMVL 预测量理论：https://cv-rmvl.github.io/docs/2.2.0/d0/da1/tutorial_extra_gyro_predictor.html
- RMVL GyroPredictor API：https://cv-rmvl.github.io/docs/2.4.0/d4/d7b/classrm_1_1GyroPredictor.html
- ROS 2 intra-process 零拷贝：https://docs.ros.org/en/humble/Tutorials/Demos/Intra-Process-Communication.html
- Fast DDS Zero-Copy：https://fast-dds.docs.eprosima.com/en/v3.4.3/fastdds/use_cases/zero_copy/zero_copy.html
- Fast DDS Shared Memory Transport：https://fast-dds.docs.eprosima.com/en/latest/fastdds/transport/shared_memory/shared_memory.html
- SPSC 无锁队列：https://github.com/rigtorp/SPSCQueue
- Linux V4L2 时间戳/曝光起始语义：https://lore.kernel.org/all/1393152034-21336-1-git-send-email-sakari.ailus@iki.fi/t/
- Kalibr 相机-IMU 时间偏移标定：https://github.com/ethz-asl/kalibr/wiki/camera-imu-calibration
- SciPy Wilcoxon 符号秩检验：https://docs.scipy.org/doc/scipy/reference/generated/scipy.stats.wilcoxon.html
- 样本量/MDE：https://www.evanmiller.org/ab-testing/sample-size.html
- 序列检验/置信序列（防窥视）：https://pubsonline.informs.org/doi/10.1287/mnsc.2024.08235
- RM 单方向阻力弹道模型：https://github.com/REALGSY/RV_Algorithm 、https://github.com/CodeAlanqian/SolveTrajectory
- TUP-Vision-2023-Based：https://github.com/tup-robomaster/TUP-Vision-2023-Based
- chenjunnn/rm_vision：https://github.com/chenjunnn/rm_vision ；rm_auto_aim：https://github.com/chenjunnn/rm_auto_aim
- ROS 2 QoS 设置：https://docs.ros.org/en/humble/Concepts/Intermediate/About-Quality-of-Service-Settings.html
- Orbbec 延迟诊断字段：https://orbbec.github.io/OrbbecSDK_ROS1/zh/source/camera_devices/6_benchmark/diagnostic_tools.html
- SCHED_FIFO 高优先级线程实践：https://source.android.com/docs/core/audio/latency/contrib
