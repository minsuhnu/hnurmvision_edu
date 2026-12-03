# 双策略自瞄工程审计（opencv 传统视觉线 / hybrid 神经网络线）

- 审计对象：/home/minsu/RM/hnurmvision_edu，分支 round12-delivery，HEAD f03332a，工作区干净（git status 无改动）。
- 审计范围：src/*.cpp/.hpp、lessons/*.cpp、include/*.hpp、io/*、CMakeLists.txt、scripts/run_realtime.sh、configs/lesson05_tracking.yaml、configs/lesson05_tracking_hybrid.yaml、configs/simulation.yaml；为核对口径另只读查阅了 experiments/run_assessment.sh、experiments/bench.py、scripts/pose_gpu_server.py、docs/*.md 与本机既有实验日志。
- 方法：纯静态文本审查（grep/read）＋对既有运行日志的轻量统计（只读 jsonl）。未编译、未运行仿真器/bench.py/GPU 命令，未修改除本文件外的任何文件。
- 本文件中的实测数字来自本机 /home/minsu/RM/r58_*…r62_*（2026-11-26 20:24–20:33 的 opencv 线闭环 run）与 /home/minsu/RM/r34/r35/r38/r50_hyb*（同日 hybrid 线 run）；这些日志被 .gitignore 排除、不属于交付物，仅作审计证据。样本量见附录 A。
- 风险等级：高＝会直接造成验收指标退化或证据失真，必须在报告中交代/修复；中＝显著影响延迟、可维护性或现场复现；低＝代码卫生/单点瑕疵。

## 0. 三条最需要写进最终验收报告的结论

1. **hybrid 线的神经网络分类在控制链路里「零消费者」，两线在控制语义上是同一套算法**。hybrid 只在 detect_opencv 的几何候选上追加 NN 分类，写回 proposal.class_id/confidence；而 lessons/lesson04_tracking.cpp:602-605 明确不使用 class_id，全仓库 grep 也证明 class_id/confidence 只出现在检测层、main.cpp 预览与日志中（lessons/lesson03_detection.cpp:630,719,739；src/main.cpp:59,67,316-329）。因此 hybrid 相对 opencv 唯一的实质差异是**额外 8.4 ms/次、每帧最多 3 次的 GPU 推理与更长的延迟尾部**（实测 hybrid result_age p99 144–160 ms、p90 103–110 ms，opencv 线 p99 81–99 ms），并因此在 result_age>150 ms 时触发 src/main.cpp:279 的 fail-closed 门控（实测每个 run 有 14–37 个预览帧超限）。结论：**正式计分继续走 opencv 线（与 README:80-81 一致），hybrid 只作为「可插拔 NN 分类」的能力演示**；报告中不得把 hybrid 描述成精度更高的第二策略。
2. **当前跟踪链路的核心性能瓶颈是 PnP 后的网格可观测精修（mesh refinement）及其每帧成本，而不是相机/检测**。lessons/lesson04_runtime.cpp:114-223 对每个 PnP 候选（通常 2 个）跑 LM，每次迭代 13 次残差评估，每次残差对 310+298 个网格顶点做 projectPoints 与 2 次 minAreaRect；实测 opencv 线（含该精修）processing_ms p50 17–21 ms、p99 25–30 ms，而纯 coast 帧仅 2–4 ms，说明「完整跟踪路径」单项就吃掉 15–19 ms，**超过 60 fps 的 16.7 ms 预算**，导致每个 run（约 40–50 s）有 0.2–20% 的提交帧被覆盖丢弃（overwritten 实测 6–616）。同时主循环结构使「解算完成→发布」还要额外等 7–11 ms（p50）。若只做一件事提升验收指标，应优先：mesh refinement 降频/降维 + 发布移出主循环，而不是继续调检测阈值。
3. **配置卫生与证据可信度存在硬伤，多个已写入报告/A-B 结论的「改动」在当前 HEAD 上根本不生效**：target_filter.* 五项（含 hybrid 线专用 depth_sigma_mm 600）自 commit 8394485 起被移除读取（现 src/lesson04_runtime.cpp:472 恒用默认值）；max_target_range_m 只有字段没有实现；hybrid yaml 的 coast_static_ms 重复出现两次且 yaml-cpp 0.7 取第一个（250 ms，不是注释以为的 100）；sinusoid_window_ms 2.0/2.6 都被 MotionBank history_s=1.6 s 截断（src/motion_predictor.cpp:255-258,293），HEAD commit f03332a 的「2.0→2.6 提升平移」不可能由该参数产生；此外 submission/ 下 19 条 hybrid run_summary **全部**使用 configs/lesson05_tracking.yaml（16 条显式传入、3 条走 bench 默认），hybrid 专用 yaml 从未进入归档证据。最终报告应把这些列成「无效/未生效项」并补一个启动时打印生效参数的机制。

---

## 1. 主循环 / 线程 / 队列架构

### 1.1 端到端链路（当前 HEAD）

相机（仿真器 ROS 图像，rgb8 1440×1080，publish 约 60 Hz）
→ IoContext 回调线程（lessons/lesson02_io.cpp:76-104）缓存 latest_image_
→ 主线程 devices.read()（lessons/lesson02_io.cpp:178-319：等图/等反馈、RGB→BGR、贴时间戳）
→ 主线程 processor.submit()（src/realtime_processor.cpp:29-37，单槽覆盖）
→ 处理器线程 run()：lesson03_detection →（可选 ROI 低阈值兜底）→ lesson04_tracking（PnP+mesh 精修+卡尔曼+运动模型+整车旋转估计）→ lesson05_aiming（弹道+提前量）→ 指令低通+开火门控（src/realtime_processor.cpp:92-178）
→ 主线程 latest() 取最近结果（src/main.cpp:265）
→ devices.write() 安全门控+DDS 发布（lessons/lesson02_io.cpp:321-455）
→ 仿真器。

关键延迟来源（带实测，见附录 A）：

| 段 | 位置 | 实测 p50/p90/p99（ms） | 说明 |
|---|---|---|---|
| 采集→read() 返回 | lesson02_io.cpp:191-234 | capture_age 33–37 / 42–46 / 48–51 | DDS 传输+回调排队为主，非本仓库算法 |
| read()→解算完成 | realtime_processor.cpp:86-180 | processing 17–21 / 18.5–22 / 25–30 | 含检测+跟踪+瞄准（mesh 精修占大头） |
| 解算→主循环发布 | main.cpp:241-288 | 额外 +7–11（由 aim.age 与 timing.result_age 之差估计） | 主循环先 read() 等下一帧，再取 latest() |
| 发布→仿真器 | lesson02_io.cpp:442 | 未单独测量 | DDS publish + 仿真收帧 |

合计 capture→publish 实测 result_age：opencv p50 62–76 ms、p90 73–87、p99 81–99、max 100–117 ms。

### 1.2 线程与队列

- 进程内固定 4 类线程：主线程、RealtimeProcessor 工作线程（src/realtime_processor.cpp:24）、ROS executor spin 线程（lessons/lesson02_io.cpp:161-171）、可选 ImageDumper 线程（src/main.cpp:138-147）；hybrid/pose 另有独立 pose worker 进程（scripts/pose_gpu_server.py）。OpenCV 全局线程数被限制为 2（src/main.cpp:202）。
- 两级队列，且两级都可能丢帧：ROS QoS 为 keep_last(1)（lesson02_io.cpp:73）→ 相机回调直接覆盖；处理器只有 1 个 pending 槽（src/realtime_processor.hpp:48、realtime_processor.cpp:33-35）→ 新帧覆盖旧帧并 ++overwritten_。实测 opencv 线每个 run（约 40–50 s）覆盖 6–616 帧（约 0.2–20%），说明管线长期跑在不低于 16.7 ms/帧的状态。
- 「完成槽」是 shared_ptr<const ProcessedFrame>（realtime_processor.cpp:46-49），主线程每次 latest() 复制 shared_ptr（非数据拷贝）；旧帧随引用释放。

### 1.3 阻塞 / 锁 / 拷贝（逐条）

- **[高] 主循环发布被「等下一帧」结构性拖延**｜位置：src/main.cpp:241-288（read 在前、latest 在后）、lessons/lesson02_io.cpp:195-200（wait_for 10 ms）。影响：处理线程算完一帧后，主线程通常正阻塞在 read() 等下一张图，指令最坏等一整帧（16.7 ms）才发布；源码注释 main.cpp:278-279「新结果一到就发指令（不再等下一帧图像）」与实现不符；docs/round22_latency_detection_research.md:7-9 也承认「解算→发布 9.1 ms p50/19.6 ms p90 未补偿」。建议：把 devices.write() 移入处理器线程（或处理器完成后条件变量唤醒主线程），并在 aim 中显式补偿发布时延；这一步不改算法即可回收约 8–10 ms。
- **[中] 指令被重复发布（同一 stale command 每输入帧重发）**｜位置：src/main.cpp:279-288。影响：新结果帧只发一次；在下一结果到来前、result_age<150 ms 时，else-if 分支又把同一 result->command（含 shoot=true）重发，发布频率接近输入帧率，DDS 与 io.jsonl 都在热路径上；若期间云台被仿真器吸附/移动，gimbal_settled 判据在重发时可能抖动。建议：只在序列号变化时发布，或把「保发」做成 10 Hz 定时器并记录序号。
- **[中] 每帧全幅图像拷贝**｜位置：lessons/lesson02_io.cpp:270-285（rgb8→BGR cvtColor 或 bgr8 clone）、src/main.cpp:151-163（ImageDumper clone，opt-in）、main.cpp:244（current = *input，仅 Mat 头）。影响：4.7 MB/帧的分配+拷贝在采集线程/主线程；rgb8 是仿真器固定格式（simulation/simulator/src/ros2/capture.rs:200），即每个控制帧都付一次彩色转换（约 0.8–1.5 ms + 4.7 MB 分配）。建议：让检测直接从 RGB 通道计算 B-R（符号取反），或在 IoContext 内复用缓冲，避免再次全幅分配。
- **[中] 每帧深拷贝整个 TrackingState**｜位置：src/realtime_processor.cpp:136（result->tracking = tracking_）。影响：TrackingState 内含 history、lateral_history、motion_bank.samples_（≤400）、rotation_estimator.samples_（≤600）、current_pnp_observations（含 std::string/vector）等，每帧复制约 70 KB 以上且触发大量 deque 节点分配，只为主线程做预览/日志。建议：PreviewSnapshot 只拷贝 main 实际使用的字段（phase/target/selected/parameters/rotation 等），或直接传递 const 指针并接受「预览落后一帧」。
- **[中] 预览路径在 display=true 时仍压在控制主循环上**｜位置：src/main.cpp:260-261（整帧灯条检测，位于 submit 之前）、292-362（预览：align_pose 全幅 cvtColor×2+calcOpticalFlowPyrLK、resize、imshow、timing 日志）。影响：configs/simulation.yaml:2 是 display: true，experiments/bench.py 与 run_assessment.sh 都原样复制该配置，所以**所有归档证据跑都在 display=true 下运行**：主线程每帧先做一次 2–4 ms 全幅检测再把帧交给处理器，预览分支还会做全幅光流，CPU 与处理器线程抢核，直接抬高延迟/丢帧；round22 的 T3 改动（main.cpp:260 按 display 门控）在这种配置下等于没改。建议：考核/bench 配置用 display:false；把预览检测改为独立低频线程/降采样；或至少把 lights 计算移到 submit 之后。
- **[高] 检测层静态可变全局状态被两个线程并发访问（数据竞争，UB）**｜位置：lessons/lesson03_detection.cpp:21（detection_options，只读启动期）、:114（g_rotation_split_hint，处理器线程每帧写 src/realtime_processor.cpp:95，主线程预览读）、:322（consecutive_empty，主线程预览与处理器线程同时 ++/读）、:560-561（hybrid 分类缓存/首选尺度）。影响：display=true 时预览调用 lesson03_lightbars→detect_opencv 与处理器线程的 detect_opencv/detect_hybrid 并发，far-recovery 的连续空检计数会被预览污染，且非原子读写在 C++ 里是 UB；g_rotation_split_hint 的读写也可能让预览看到撕裂值。建议：把检测状态收进 DetectionContext，或把预览检测挪到处理器线程/用原子量；display=false 时风险消失。
- **[低] 分辨率变化分支在运行期重新解析 YAML**｜位置：src/main.cpp:247-255（load_calibration(config) 仅用于打印）。影响：分辨率变化时多一次文件解析，一次性；若 YAML 被外部改动/删除会在运行中抛异常。建议：启动时缓存配置。
- **[低] 退出路径正常**｜位置：src/main.cpp:363-370、realtime_processor.cpp:56-65、lesson02_io.cpp:457-528。影响：SIGINT/SIGTERM → 停循环 → 发布 STOP → join 线程 → 关闭 DDS；未见资源泄漏。注意若处理器线程正卡在 pose socket recv，join 最多额外等 2 s（见 1.4）。

### 1.4 opencv 与 hybrid 路径差异（检测后端 / 位姿来源 / 回退 / 预算）

- 分发点：lessons/lesson03_detection.cpp:818-831（RM_DETECTOR=opencv/pose/hybrid，非法值 :829 抛错）。RM_DETECTOR 由 src/main.cpp:214 读取并透传给处理器（realtime_processor.cpp:14）；默认 opencv。
- opencv：detect_opencv（lesson03_detection.cpp:301-353）＝ B-R/R-B 差分 → 双色阈值 → 轮廓 → 灯条配对 → 可选亚像素/粘连再分割 → 候选；纯几何，无模型依赖。
- hybrid：detect_hybrid（lesson03_detection.cpp:543-771）＝ 先完整跑 detect_opencv 得到候选（:582），再对每个候选按颜色与几何裁 3.75/7.0/9.5/6.0 倍灯条跨度的小图，逐张跑 detect_pose（640 letterbox → blobFromImage → 神经网络 → 80/40/20 三尺度解码 + NMS）；命中 IoU/尺寸/置信度/边际门限后写回 class/confidence，失败则保留 opencv 几何、class=-1（:739-744）。→ **控制层只看 corners/large_armor，所以 hybrid 返回的候选集合与 opencv 完全相同**（见第 4 节）。
- pose 纯后端：detect_pose（lesson03_detection.cpp:355-446）直接对整帧 letterbox 到 640 推理；但 src/realtime_processor.cpp:14-18 在 backend 不是 opencv/hybrid 时清空 state.parameters.models，跟踪层因此每帧在 lessons/lesson04_runtime.cpp:629-633 返回「no declared observation model」→ 永远 miss → **pose 模式没有任何控制输出**，而 scripts/run_realtime.sh:14,45 仍把它当合法模式。这是「入口与实现不一致」的硬伤。
- 位姿推理通道：src/pose_inference.cpp:96-117。选择顺序为「RM_POSE_SOCKET（本机 Unix socket，CUDA worker）→ 否则 CPU OpenCV DNN ONNX」；socket 分支是静态单连接（:99-104），CPU 分支静态 Net（:105-116，DNN_BACKEND_OPENCV/DNN_TARGET_CPU）。协议固定 1×3×640×640 float32 输入（4.9 MB/次）与三尺度 float32 输出，超时 2 s（:31-33）。
- 推理预算与缓存：每帧最多 RM_HYBRID_INFERENCE_BUDGET（默认 3，lesson03_detection.cpp:574-579）次推理；分类缓存 verified TTL 2000 ms、rejected TTL 300 ms（:565-571）；单次成本实测约 8.4 ms＝blobFromImage 2.8 + socket 0.4 + 服务端 5.5（docs/round22_latency_detection_research.md:14）。因此 hybrid 的 p50 与 opencv 接近，但 p90/p99 被推理帧拉高（附录 A：p99 71–76 ms vs opencv 25–30 ms）。
- 失败回退：socket 连接/收发异常时 PoseConnection::infer 会 reset(fd) 并重新抛错（pose_inference.cpp:65-67），下一帧重连；**首帧选定 socket 后不会在运行期回退到 CPU ONNX**；检测异常被 realtime_processor.cpp:174-178 捕获，整帧清空检测与指令，主循环每 2 s 打印一次「Detector unavailable」（main.cpp:271-274）。worker 进程死亡时没有任何重启/降级/证据标记（见 4.3）。

---

## 2. 性能热点

### 2.1 实测（当前 HEAD 代码 era，opencv 线 vs hybrid 线）

| 指标 | opencv 线 r62_static / r62_rot / r58_trans / r61_sin26 | hybrid 线 r34/r35/r38/r50 |
|---|---|---|
| processing_ms p50 | 20.6 / 17.1 / 20.1 / 17.4 | 18.2–18.7 |
| processing_ms p90 | 22.0 / 18.5 / 21.7 / 18.4 | 26.7–30.8 |
| processing_ms p99 | 29.7 / 25.0 / 30.1 / 25.7 | 62–80 |
| 纯 coast 帧 processing p50 | 2.1–4.4 ms | — |
| result_age p50/p90/p99/max | 75.5/86.9/98.8/116.9；61.6/72.6/80.8/97.9；69.2/83.3/95.9/114.6；62.9/74.8/81.9/100.3 | 66.6/102.8/160.3/199.5；73.1/109.6/150.0/212.1；72.0/108.6/150.7/195.5 |
| result_age>150 ms（触发 main.cpp:279 fail-closed） | 0 / 0 / 0 / 0 | 37 / 25 / 24（次 / run） |
| overwritten（每 run） | 616/2481 帧、149/3053、484/2660、6/2927 | 架构相同，队列同 |

结论：opencv 线 processing p50 已在 60 fps 预算（16.7 ms）之上，hybrid 线只是把尾延迟进一步拉长并真实触发了「丢控制」门控。

### 2.2 逐条热点

- **[高] mesh refinement 是最大单项开销**｜位置：lessons/lesson04_runtime.cpp:771-789（对每个通过筛选的 PnP 候选都调用）、:114-223（refine_mesh 实现）。影响：每次残差要 projectPoints 310+298 个网格顶点（configs/lesson04_lamp_meshes.json 实测顶点数）并做 2 次 cv::minAreaRect；雅可比用中心差分（每次迭代 12 次残差 + 1 次尝试 = 13 次），最多 20 次迭代；IPPE 通常给 2 个候选，单帧可达数百次残差评估、30 万级点投影。实测完整跟踪帧 17–21 ms、纯 coast 帧 2–4 ms，精修单项估计 10–15 ms。建议：① 只精修最终选中的 1 个候选；② 网格降采样（几十个顶点足够灯条端点拟合）或预计算；③ 用解析雅可比/边缘点采样替代 608 点 projectPoints；④ 精修按帧间隔降频（如每 2 帧一次）；⑤ A/B 关闭 mesh_refinement_enabled 验证收益。这也是「有控制但帧被覆盖」的第一因。
- **[高] hybrid 推理尾延迟**｜位置：lessons/lesson03_detection.cpp:651-707（上下文循环、最多 budget 次 detect_pose）。影响：实测 p90 +8–12 ms、p99 +40–50 ms；触发 result_age>150 ms 的 fail-closed（数据见 2.1），直接损失控制/开火帧。建议：把 NN 分类彻底异步化（后台线程+缓存，控制只用 opencv 候选），或把 budget 默认降到 1、仅在缓存未命中且目标稳定时推理；在 main 日志/证据里记录 hybrid 推理次数与超限帧数。
- **[中] 全帧检测存在重复计算**｜位置：lessons/lesson03_detection.cpp:304-305（cv::split 分配 3 幅全图）、src/main.cpp:260-261（预览再跑一次全幅检测）、main.cpp:300-304（预览 hybrid 还要 verified_current_lights/align_pose）。影响：display=true 的全部证据跑都有 2 份检测；主线程 2–4 ms 检测挡在 submit 前，等价给每帧起手加延迟。建议：见 1.3 同条。
- **[中] PnP 前的几何/标定校验每帧重复做且每候选再做一遍**｜位置：lessons/lesson04_tracking.cpp:226-229（validate_calibration + validate_geometry，含 2 次 SVD）、:147（evaluate_pnp_candidate 里每个候选再 validate_calibration）、:238-252（solvePnPGeneric + 候选评估）。影响：每帧多次 3x3/4x4 convertTo/checkRange/SVD，几十 µs 级，虽非主因但与 17 ms 同处热路径；还有 std::set 每次构造分配。建议：标定校验结果启动时算一次（CameraCalibration 加 valid 标志）；几何校验只对首帧/参数变化时做。
- **[中] 每帧多次运动模型/旋转模型拟合**｜位置：src/motion_predictor.cpp:240-265（每帧 observe；每 2 帧 validate 对 4 种模型各 fit 一次，其中正弦搜索 25+15 次拟合 :106-134）、:601-655（每帧 estimate 再 fit 一次）；src/rotation_model.cpp:109,112-413（每帧 recompute：2×17 个候选角速度 × O(n) 展开拟合 + 4 轮 LS + 多个 vector/排序）。影响：单帧约 0.2–0.6 ms 量级、伴随数十次小分配；不是首因，但与 mesh 精修叠加后推高 p99。建议：模型拟合按结果年龄/目标类型降频，validate 与 estimate 合并。
- **[中] 热路径 JSON 日志**｜位置：src/realtime_processor.cpp:181-247（aim_log 每帧 1–2 KB，含 debug_string 动态分配，flush 每 100 帧 :246；整段在 try 之外）、src/main.cpp:103-122（detection_log 每帧，位于 publish 之前）、main.cpp:352-357（timing_log）、lessons/lesson02_io.cpp:381-406（io_log 每次 write）。影响：bench/run_assessment 默认开启 RM_AIM_LOG/RM_DETECTION_LOG/RM_TIMING_LOG/RM_IO_LOG，格式化与每 100 帧一次的 flush 会造成周期性 I/O 抖动；日志本身在处理器线程帧尾。建议：异步日志线程/批量写，aim_log 每帧仅写必要字段，flush 放独立定时器；测量延迟时默认关闭日志（或报告注明日志开启）。
- **[中] 图像落盘 opt-in 成本**｜位置：src/main.cpp:125-198（submit 在控制线程 image.clone()，:160；队列 8 帧 × 4.7 MB，:156-159；imwrite 在 worker）、main.cpp:262。影响：--images 时每 2 帧一次 4.7 MB 拷贝+JPEG 编码；written_/dropped_ 计数从未输出（:196-197）。建议：仅在离线采集时开；clone 移入 worker 或直接写 PPM；输出 dropped 统计。
- **[低] 弹道 drag 路径的潜在爆炸**｜位置：lessons/lesson05_aiming.cpp:28-106（RK4 81 次试探 + 40 次二分，每次最多 4000 步）、:144-244（外迭代最多 30 次）、:211-226（RM_BALLISTIC_DRAG 环境变量，默认关）。影响：一旦现场把 RM_BALLISTIC_DRAG=1，单帧可能 10–50 ms 且无超时保护；默认关闭所以当前不生效。建议：drag 弹道做缓存/查表并加速度上限，或 aim_log 记录启用状态。
- **[低] cv::setNumThreads(2) 与两个 OpenCV 热点线程并存**｜位置：src/main.cpp:202。影响：主线程预览 + 处理器线程各自内部并行被限制，CPU DNN 回退时更慢；好处是减少抖动。建议：display=false 时允许处理器用满核，或按后端设置。
- **[低] RM_PREVIEW_FPS 解析可抛未捕获异常**｜位置：src/main.cpp:217-219（std::stod）。影响：非法环境变量直接 std::terminate，无友好报错。建议：from_chars/异常捕获。
- **[中] 执行链路时延补偿不足**｜位置：lessons/lesson05_aiming.cpp:125-136（image_age+extra_lead+lead_bias）、configs/lesson05_tracking.yaml:18（aim_lead_ms: 5.0）。影响：实测「解算→发布」额外 7–11 ms p50（主循环等图）未被 aim_lead 覆盖；旋转靶路径用 now-anchor 抵消处理时间（lesson05_aiming.cpp:154），但同样不含主循环等待/发布时延。对平移靶是系统性欠给 yaw 提前量。建议：先修主循环发布（2.2 上一条），再把 aim_lead 调到实测残余时延并重新 A/B。
- **[中] 两处会话标定常数硬编码在 YAML**｜位置：configs/lesson05_tracking.yaml:165,169（aim_vertical_bias_mm 32、aim_lead_bias_ms 45）。影响：它们是针对当前仿真/当前机器的经验修正（注释写明依据），换分辨率/曝光/机器可能失配，属于「过拟合现场」的证据风险。建议：报告里明确适用条件，启动日志打印实际值；换机按标定流程重测。

---

## 3. 稳定性与健壮性

### 3.1 异常 / 超时 / 故障恢复

- **[高] 检测/推理异常没有降级路径**｜位置：src/realtime_processor.cpp:174-178（try/catch → result->error，清空检测与指令）、src/main.cpp:271-274（仅每 2 s stderr 提示）。影响：pose worker 崩溃、socket 超时、非法 RM_DETECTOR、ONNX 输出不符等任一情况都会让控制完全中断直到恢复；没有「hybrid→opencv」「CUDA→CPU」运行期回退（pose_inference.cpp:99-104 一旦选 socket 就固定），也没有重试退避。建议：增加后端健康状态机（连续 N 帧失败→切换 opencv/CPU 并记录日志），或至少在证据里标记 degraded。
- **[高] 评测不会因 pose worker 死亡而中止/标记**｜位置：experiments/bench.py:520-538（只启动与等 ready，后续循环只检查 simulator/training/recorder，见 :592-605）、scripts/run_realtime.sh:108-119（启动 worker 后不再监管）。影响：hybrid 评测中途 worker 挂掉时，成绩会以「无控制」被当作有效数据写入 run_summary，provenance 只记录哈希不记录存活；run_realtime 现场演示也会静默失去控制。建议：bench/run_realtime 增加 worker 存活监控，死亡即标记 attempt invalid 并输出证据。
- **[中] 处理器线程缺少最终兜底**｜位置：src/realtime_processor.cpp:92-178（try 仅包住检测/跟踪/瞄准；aim_log 序列化在 :181-247 的 try 之外）、:67-253（run() 无外层 catch）。影响：bad_alloc/序列化异常会逃出线程 → std::terminate；主循环也没有线程存活检测，只靠 result_age>150 ms 静默地发零指令，现场看起来像「检测不到目标」。建议：run() 外层 try/catch 并把 fatal 状态暴露给 main（completed_ 里加 error/health 字段），main 超时后打印明确原因。
- **[中] 时间同步与数据新鲜度门限**｜位置：lessons/lesson02_io.cpp:86-96,116-120（ROS stamp 与 steady clock 配对，时基差 >5 s 回退接收时刻）、:210-214,229-233（反馈/图像 >500 ms 丢弃）、include/pose_history.hpp:15-27（pose 插值要求相邻姿态间隔 ≤0.1 s，否则整帧丢弃）。影响：反馈频率短暂掉到 10 Hz 以下时，read() 会整帧丢弃（不报错），跟踪靠 coast 撑 50–120 ms，超过就丢控制；时基抖动也会让 image_age 失真进而影响提前量。建议：单独统计并报告 read 丢帧原因；pose_at 允许更长外推或最近邻兜底。
- **[中] 目标丢失 / 重捕 / 参数耦合（分散在运行时）**｜位置：src/lesson04_runtime.cpp:56-108（coast：旋转 120 ms、近静止 100 ms、运动 50 ms）、:901-926（换板/innovation 重捕）、:771-789（mesh 精修失败整帧 miss）、:564-570（gap/temp_lost）。影响：多种重捕/coast 阈值以硬编码+少量 YAML 混合；mesh 精修失败（实测 r62_rot 全程 12 次「mesh observable refinement rejected」）会直接 coast；max_target_range_m 注释承诺的「伪甲 10–34 m 直接丢弃」在代码里根本没有实现（见 3.2），场景出现场地灯具伪配对时没有兜底。建议：补实现或删注释；把丢检/coast/重捕/mesh 拒绝计数写进 run_summary。
- **[中] 仿真器断连与进程退出**｜位置：src/main.cpp:283-288（无输入且 50 ms 未写指令时发零指令）、lessons/lesson02_io.cpp:372-378（can_control 需 auto_aim 模式+反馈新鲜）、:457-528（close 发 STOP+30 ms）。影响：断连时 fail-closed 行为正确，恢复后自动继续；但没有「连接丢失/恢复」日志事件，长断连时进程常驻。建议：断连计数+日志。
- **[低] 资源泄漏**｜位置：全部 RAII：socket/线程/ofstream/cv::Mat。影响：未发现泄漏；ImageDumper 的 written/dropped 未使用。建议：补统计输出即可。
- **[中] 现场无头环境启动风险**｜位置：configs/simulation.yaml:2（display: true）、src/main.cpp:229-232（namedWindow 在 devices.open 之前，无 DISPLAY 时抛 cv::Exception 未捕获）、scripts/run_realtime.sh（不检查 DISPLAY）。影响：现场若只跑无头服务器，默认配置启动即崩，且发生在 IO 打开之前（无安全停止发布）。建议：launch 脚本检查 DISPLAY 或显式传 display:false 的副本；main 捕获 namedWindow 异常并降级为无预览。

### 3.2 配置重复 / 未生效项（grep 同名 key + 版本核实）

| 配置项 | 位置 | 实际生效行为 | 风险 |
|---|---|---|---|
| target_filter.*（lateral/depth/accel/max_gap/outlier 五项） | configs/lesson05_tracking.yaml:129-134、lesson05_tracking_hybrid.yaml:121-126；src/lesson04_runtime.cpp:472 | 从未读取：s.target_filter.configure(TargetFilterParameters{}) 恒用默认 20 mm/350 mm/3.0/300 ms/80 mm。该读取逻辑由 commit d1a1fe7 引入、被 8394485（round16 final, 13:26）删除；同日 16:34 的 hybrid 专用 yaml（depth 600）因此从诞生起就是死配置 | 高 |
| max_target_range_m | include/tracking_state.hpp:148、configs/*.yaml:9 | 无实现：load_tracking_state 不读该键，tracking 代码也没有距离门限；注释宣称的「10–34 m 伪甲直接丢弃」不存在 | 中 |
| coast_static_ms（hybrid yaml 重复） | configs/lesson05_tracking_hybrid.yaml:115 与 :131 | yaml-cpp 0.7（build/training ldd 确认链接 /usr/lib/x86_64-linux-gnu/libyaml-cpp.so.0.7）对重复 key 取第一个（node_data::get 线性扫描首个匹配、insert_map_pair 只 append，已反汇编核实）→ 实际 250 ms；opencv 线 yaml 只有 100 ms。两线静态靶 coast 行为不同且与注释相反 | 高 |
| sinusoid_window_ms | configs/lesson05_tracking.yaml:103（2600）、hybrid yaml 缺失（默认 2000）；include/motion_predictor.hpp:81 history_s=1.6（无 YAML 入口）、src/motion_predictor.cpp:255-258,293 | 2.0 与 2.6 都被 1.6 s 历史窗截断，拟合窗实际恒为 1.6 s；HEAD commit f03332a「2.6 覆盖 0.83 周期→平移 94.2% vs 91.2%」不可能是该参数造成（当前 20:24–20:33 的 r60/r61/r62 A/B 也据此无效） | 高 |
| fire_min_facing: 0.5 | configs/*.yaml:186/178；include/rotation_model.hpp:56-64、src/realtime_processor.cpp:172 | 四槽位最正对板 facing 恒 ≥0.707 > 0.5，门控永远为真（round20 文档亦承认）→ 死配置 | 低 |
| prediction_horizon_ms: 250 | src/main.cpp:346（仅预览投影）、src/lesson04_demo.cpp | 控制链路（aiming 用弹道飞行时间）不消费；只影响预览画线 | 低 |
| models.large / large_armor | lessons/lesson03_detection.cpp:246,267（max_bar_ratio>0 时大板候选全部 continue）、:629（按 large 选模型） | 考核三靶全为小板且默认策略拒绝大板 → large 模型与整套大板逻辑在默认配置下是死代码 | 低 |
| kArmorNormalTilt | include/rotation_model.hpp:36 | 定义后无任何引用（死常量） | 低 |
| aim_slot_hysteresis | src/lesson04_runtime.cpp:373,894 使用；lessons/lesson05_aiming.cpp:162 又硬编码 0.10 | 双门控：调大 YAML 后第二道硬编码 0.10 仍会限制换板；当前两线都是 0.10 所以未暴露 | 低 |
| display: true | configs/simulation.yaml:2 | 归档证据全部沿用；预览路径参与控制线程（见 1.3） | 中 |
| lesson04.yaml 默认跟踪配置 | src/realtime_processor.cpp:12-13（RM_TRACKING_CONFIG 缺省） | 不带环境变量直接跑 build/training 会用 lesson04.yaml（confirm 3、velocity_window 0.2、fire_stable_frames 4、aim_lead 25 ms、无 aim bias 等），与所有脚本口径不一致 | 中 |
| RM_CONFIG | lessons/lesson03_detection.cpp:42（检测层另行读取检测开关的 YAML） | 可与 main 的 argv[1] 指向不同文件 → 检测开关与实际配置不一致（仅影响 lightbar_subpixel/split_merged）；启动日志不打印 | 低 |
| detection.lightbar_subpixel / split_merged_bars | simulation.yaml:23,26；lesson03_detection.cpp:67-119 | 生效（环境变量优先，其次读 /proc/self/cmdline 的 argv[1] 配置）；但生效值不打印，无法从证据回读 | 低 |

补充：hybrid yaml 与主 tracking yaml 的差异远大于 docs/hybrid_tracking_config.md:40 声称的「只差一行 depth_sigma」——实际差异为 depth_sigma（且无效）、max_error_mm 80→60、缺少 sinusoid_window_ms、coast_static_ms 重复（250 vs 100）。其中 max_error_mm 60 在 round20 文档里已被证明会让平移靶 7–16% 帧退化为无模型（docs/round20_research_synthesis.md:36,64-65），即 hybrid 专用 yaml 是一个「夹带了已知退化参数且核心参数无效」的陈旧快照（创建于 167b644，16:34，基于 round20 修改前的 main yaml）。

### 3.3 环境变量开关与默认值（现场行为漂移点）

| 变量 | 读取位置 | 默认 | 说明/风险 |
|---|---|---|---|
| RM_DETECTOR | main.cpp:214、detection:820、realtime_processor.cpp:14 | opencv | 非法值不在启动时失败，而是每帧抛错被捕获，表现为「Detector unavailable」；三个消费者各自读取 |
| RM_POSE_SOCKET / RM_POSE_MODEL | pose_inference.cpp:99-107 | 无 | 两个都不设时 hybrid/pose 每帧抛错；一旦 socket 设定不会回退 |
| RM_PREVIEW_FPS | main.cpp:217 | 60 | stod 异常未捕获；范围 10–120 校验 |
| RM_IMAGE_DUMP/EVERY/QUALITY | main.cpp:128-137 | 关/2/90 | 打开后控制线程 clone 全幅图（见 2.2） |
| RM_DETECTION_LOG / RM_TIMING_LOG / RM_AIM_LOG / RM_IO_LOG | main.cpp:221-226、realtime_processor.cpp:69、lesson02_io.cpp:383 | 关 | bench 全开；热路径日志（见 2.2） |
| RM_HYBRID_LOG | detection:747 | 关 | 静态 ofstream，逐帧写全部候选 |
| RM_HYBRID_MIN_CONF / MIN_MARGIN / INFERENCE_BUDGET | detection:546-579 | 0.55 / 0.10 / 3 | 非法值静默回退默认；不打印 |
| RM_HYBRID_CLAHE / CLIP | detection:486-496 | 关/2.0 | 仅 CPU 预处理 |
| RM_LIGHTBAR_SUBPIXEL / SPLIT_MERGED / FAR_RECOVERY / FAR_RECOVERY_FRAMES / LIGHTBAR_THRESHOLD | detection:67-119,313-348 | 关/关/开/12/70 | 多个静态变量只初始化一次；场景切换不重置 |
| RM_ARMOR_RATIO_MAX / ARMOR_SIZE_POLICY | detection:804-816 | 3.0/small | 覆盖 YAML 检测策略 |
| RM_TRACKING_CONFIG | realtime_processor.cpp:12 | configs/lesson04.yaml | 见 3.2 |
| RM_TARGET_FILTER | lesson04_runtime.cpp:840-843 | 开 | 仅总开关，滤波器参数仍是默认（不再读 YAML） |
| RM_BALLISTIC_DRAG / CD / MASS / DIAMETER | lesson05_aiming.cpp:211-226 | 关/0.47/0.0032/0.017 | 打开后单帧弹道成本可能爆炸（见 2.2） |
| RM_POSE_PYTHON / RM_POSE_WEIGHTS / RM_POSE_ONNX / RM_POSE_DEVICE | scripts/run_realtime.sh:4-5,11,50 | 本机 conda python/外部权重 | 全部依赖仓库外文件（见 3.4） |

结论：环境变量面数量多、分散在多个翻译单元、启动时不打印生效值；任何一项现场被 shell 残留值污染都会造成与证据不一致的行为。建议增加统一 --dump-effective-config：打印 detection/tracking/aim 全部生效参数 + 环境变量覆盖 + yaml 哈希。

### 3.4 外部依赖 / 现场可复现性

- **[中] 模型与权重不在仓库**：git ls-files 无任何 models/*.onnx/*.pt；run_realtime.sh:50-53 指向 models/armor_pose_640.onnx 或 ../hnurmvision_edu-model/models/...（本机存在），CUDA 权重默认 models/armor_pose.pt 或 ../week3/week3_submission/03_improved_pose/weights/best.pt（本机存在）；experiments/bench.py:43-44 更是写死绝对路径 /home/minsu/RM/week3/...。影响：换机器后 hybrid/pose 无法启动，opencv 线不受影响；run_realtime 不校验哈希（bench 会校验 ready.json 里的 weights_sha256，见 bench.py:536-538，这点做得好）。建议：权重放仓库外部依赖清单并记录 sha256，run_realtime 也校验；报告明确「opencv 线零外部模型依赖」。
- **[中] 启动链路强依赖 ROS 2 Humble + 自定义 interfaces + X11 + fastdds profile**：scripts/run_realtime.sh:124-131、experiments/run.sh:6-12。影响：与课程环境一致，但不满足「单二进制可复现」；建议最终报告写清环境清单与 SHA。
- **[低] --fire 临时配置不清理**：run_realtime.sh:61-68（mktemp 后无 trap 删除）。影响：/tmp 残留；无害但不整洁。

---

## 4. 两策略一致性风险

- **[高] 在同一 tracking 配置下，hybrid 与 opencv 的控制行为是同一套算法**：class_id/confidence 在 tracking/aiming 中无消费者（lessons/lesson04_tracking.cpp:602-605 注释与代码；grep 结果见附录 C），hybrid 返回的 corners/large_armor 与 detect_opencv 完全相同（detection:582,744）。两线指标差异只能来自时序（推理尾延迟→丢帧/coast/fail-closed），不能来自「检测更准」。报告应据此写清 hybrid 的定位，否则答辩「hybrid 为什么平移反而更低」无法自洽。
- **[高] 归档证据里的 hybrid 从未使用 hybrid 专用 yaml**：submission/ 下 62 条 run_summary 中 19 条 detector=hybrid，其中 16 条显式 --tracking configs/lesson05_tracking.yaml、3 条省略（bench 默认同为该文件），0 条使用 lesson05_tracking_hybrid.yaml（本机临时 run 如 /home/minsu/RM/r38_hyb_rot 除外）。因此 docs/hybrid_tracking_config.md 中「depth 350→600 使 hybrid 平移 80.8→86.7」的因果不成立：①该参数在代码里不生效；②归档证据从未按 hybrid yaml 跑过。实测 r34_hyb_trans vs r35_hyb_d600（16:23/16:25，均在 8394485 移除读取之后）的差异只能是会话噪声（两份 run 的 processing 分布 p50 18.4/18.7、p90 26.7/30.8 也几乎一致）。
- **[高] 评测入口无法按线切换配置**：experiments/run_assessment.sh:14-16 用一个 tracking 变量同时跑 hybrid 与 opencv（:25 循环）；scripts/run_realtime.sh:7 默认 --tracking 主 yaml、:9 默认 mode=opencv，hybrid 需人肉加 --tracking。建议：要么删掉 hybrid 专用 yaml（承认两线共用配置），要么把 per-line config 做成 bench/run_assessment 的一等参数并在 provenance 里记录解析后的 yaml 哈希。
- **[中] 无 CUDA 时的回退语义在两套入口不一致**：run_realtime.sh:47-49（auto→nvidia-smi 可用即 cuda）与 :91-95（CPU 时要求 ONNX 存在，否则 exit 2）vs bench.py:525-538（hybrid/pose 一律起 CUDA worker，无 CPU 分支，缺权重/python 直接退出）；pose_gpu_server.py:50-51 无 CUDA 直接 raise。且即便 CPU ONNX 可用，hybrid 每帧最多 3 次 640 CPU 推理（blobFromImage 单次实测 2.8 ms，OpenCV DNN 前向按 640 规模通常数十 ms）+ cv::setNumThreads(2) 限制，实际无法实时；脚本没有任何帧率/延迟告警。建议：CPU 分支只允许 opencv；hybrid 在 CPU 上直接拒绝启动或打印醒目警告。
- **[中] 外部权重/模型依赖是 hybrid 与 pose 的额外现场风险**（见 3.4）；opencv 线零外部模型依赖，这也是 README:80-81 推荐正式计分走 opencv 的原因，应在最终报告里引用并以数据支持。
- **[中] 相机安装角硬编码**：lessons/lesson05_aiming.cpp:237（pitch = 25*kPi/180 - ballistic.theta）与 configs/simulation.yaml:36-38 的 R_camera2gimbal（25°）注释耦合；若现场改外参/换云台而未改代码，pitch 系统性偏 1° 量级 → 垂直脱靶。建议：从 calibration.camera_to_gimbal 推导安装俯仰角传入 aiming（或显式 YAML 项+启动校验）。
- **[中] 现场可复现性靠两处会话标定常数（vertical bias 32 mm、lead bias 45 ms）**：见 2.2 最后一条。换机/换曝光后需重标；建议报告写明标定条件并保留「偏置=0 的基线」对比数据。
- **[低] pose 模式在两线之外是坏的功能面**：见 1.4；建议要么修（用 NN 角点做 PnP，需与网格模型对齐）要么在脚本/README 标注「仅检测演示，无控制」。

---

## 5. 可疑实现与答辩会被追问的点

（grep TODO/FIXME/HACK：src/、lessons/、include/、io/ 内为 0 条；只有 simulation/simulator/third_party 与 package.xml 有第三方 TODO，不在本仓库自研范围。因此答辩时问题会更集中在「未生效配置」与「注释与实现不符」上。）

1. 「hybrid 到底带来了什么？」答：一个可插拔的 NN 分类器（class/confidence 目前只进预览与日志），控制几何与 opencv 完全一致；实测只增加尾延迟并触发丢控制。如果评委追问价值，应给出「可插拔架构 + 分类可用于未来按数字选板/大板分辨」的路线图，同时承认当前对闭环指标无正向贡献。
2. 「为什么 60 fps 相机，处理 p50 要 17–21 ms、还会覆盖丢帧？」位置：src/lesson04_runtime.cpp:114-223+771-789（mesh 精修）、src/realtime_processor.hpp:48（单槽队列）、src/main.cpp:202。答：mesh 精修是主因（608 顶点×每候选 LM）；目前靠 coast 与 fail-closed 维持安全，实测 20 s 覆盖 149–616 帧；改进方案见 2.2。
3. 「configs/lesson05_tracking_hybrid.yaml 与 docs 说只差 depth_sigma，为什么代码里根本没读 target_filter？」位置：src/lesson04_runtime.cpp:472（回归于 8394485）、docs/hybrid_tracking_config.md:19-31。这是最容易被抓的一条：必须主动承认「参数未接线 + 证据未使用该 yaml」，并把历史 depth 600 A/B 降级为「无因果证据」。
4. 「HEAD commit 说 sinusoid 窗 2.0→2.6 带来 94.2%，为什么 motion_predictor 的 history_s 是 1.6？」位置：include/motion_predictor.hpp:81、src/motion_predictor.cpp:255-258,293。答：当前实现下 2.0/2.6 等价，该 commit 的收益不能归因于窗口；需要补 history_s 可配或把窗参数限制在 history_s 内并重跑。
5. 「fire_min_facing 0.5 真的在门控吗？」位置：lesson05_aiming.cpp:154-166、realtime_processor.cpp:172、rotation_model.cpp:53-65。答：四槽位最正对 facing≥0.707，0.5 永不触发；若想用它限制侧向射击，阈值需 >0.707 并重新 A/B。
6. 「为什么注释说丢弃 10–34 m 伪甲，代码里搜不到 max_target_range_m？」位置：include/tracking_state.hpp:145-148、configs:7-9。答：字段和注释是 round16 加的，门限逻辑从未实现（也没有读取），需补实现或删注释；答辩不要引用这条「已完成」。
7. 「静态变量会不会跨线程/跨帧串？」位置：lesson03_detection.cpp:21,114,322,560-561。答：display=true 时预览与处理器并发调用检测层，存在数据竞争与 far-recovery 计数污染；改法见 1.3。
8. 「aim_log 每帧写、flush 每 100 帧，会不会影响延迟？」位置：realtime_processor.cpp:181-247、main.cpp:352-357。答：bench 默认全开日志，序列化/周期性 I/O 都在热路径；建议测量延迟时关闭或异步化，并在报告标注日志口径。
9. 「hybrid 的 GPU worker 挂了会怎样？」位置：pose_inference.cpp:65-67、bench.py:520-538、run_realtime.sh:108-119。答：每帧抛错→检测清空→每 2 s 打一行 stderr→控制中断；bench 不监控 worker、不标记无效。这是证据可信度问题，必须现场演示前验证 worker 存活。
10. 「为什么 --mode pose 跑起来完全没有控制？」位置：realtime_processor.cpp:14-18、lesson04_runtime.cpp:629-633、run_realtime.sh:14,45。答：tracking models 被清空，每帧 miss；pose 目前只是检测演示。
11. 「25° 安装角、0.22 s 名义提前量、0.10 迟滞为什么都写死在代码里？」位置：lesson05_aiming.cpp:162,237、lesson04_runtime.cpp:888、main.cpp:279,293,294,304。答：历史调参产物，未参数化；建议提取为配置并与 YAML/外参做一致性校验。
12. 「同类问题还有哪些硬编码？」640 输入/三尺度 80/40/20/14 类（detection:356,380-383,433）、hybrid crop 倍数 3.75/7.0/9.5/6.0（:477）、缓存 TTL 2000/300 ms（:565-566）、检测阈值 70/40/130（:313,351,163）、关联门限 100 px、fire 判据 0.016/0.007（simulation.yaml:7-8）、prediction_horizon 只影响预览（main.cpp:346）、kArmorNormalTilt 死常量（rotation_model.hpp:36）、loader 0.22（lesson04_runtime.cpp:888）。
13. 「测试覆盖到哪？」CMakeLists.txt:32-41 默认只构建 lightbar_refine_test；lesson04 PnP/tracking、rotation、lesson05 aiming 测试默认 OFF（:44-57,:69-80）→ 默认 ctest 不覆盖跟踪/火控，且 training 目标没加 -Wall（:24-25 对比 :17,:28）。答辩时不能声称「有完整回归测试」，应说明需 -DBUILD_LESSON04_PNP_TEST=ON 等手动开启。
14. 「日志里的处理时间为什么和文档 8.4 ms 的 hybrid 附加成本对不上？」答：8.4 ms 是单次推理成本，不是每帧；缓存把触发率压到部分帧，但触发帧会把 processing 拉到 30 ms+（p90）甚至 70 ms+（p99），叠加主循环等图后触发 result_age>150 ms。现场如果被问「为什么 DPS 会掉」，用 r50/r38 的 result_age>150 计数回答。

---

## 附录 A：实测方法与数据（只读日志）

- 方法：对 aim.jsonl 取 processing_ms/age_ms；对 timing.jsonl 取 result_age_ms/capture_age_ms（仅 display=true 的预览 tick 记录）；统计 p50/p90/p99/max 与 >150 ms 计数；diagnostic 前缀用于区分「PnP+mesh 精修」与 coast。脚本为一次性 python，未写入仓库。
- 数据源（本机、非交付物）：
  - opencv 线（当前 HEAD 代码/配置）：/home/minsu/RM/r62_static（2481 帧）、r62_rot（3053）、r58_trans（2660）、r61_sin26（2927）。
  - hybrid 线（同日、mesh 精修已存在）：/home/minsu/RM/r34_hyb_trans（2416）、r35_hyb_d600（2295）、r38_hyb_rot（2365）、r50_hyb_rot（2482）。
- 已核对的诊断分布：r62_static mesh_used 2480/2481；r62_rot mesh_used 2216、coast 545、no_assoc 140、mesh_rejected 12；证明「精修帧 17–21 ms、coast 帧 2–4 ms」的分层。
- 注意：这些 run 均为 display=true + 全量日志（bench 默认），因此 processing 包含与主线程的 CPU 竞争；若关闭日志/预览，绝对值会更低，但相对排序（mesh >> hybrid 缓存未命中 >> 其他）不变。

## 附录 B：建议修复优先级（面向验收）

P0（不改算法、收益/风险比最高）
1. 把 devices.write() 移入处理器线程（或完成即唤醒主线程），消除「解算→发布」多等 7–11 ms（src/main.cpp:241-288 + realtime_processor.cpp:248-251）。
2. mesh 精修降本：只精修最终候选 1 个 + 网格降采样/解析雅可比 + 每 2 帧一次；用 A/B 验证 processing p50 落到 16.7 ms 以下（lessons/lesson04_runtime.cpp:114-223,771-789）。
3. 修配置卫生：恢复 target_filter YAML 读取或删除该段；删 max_target_range_m 或实现；修 hybrid yaml 重复 key/陈旧参数；把 history_s 做进 YAML 或禁止 window>history；启动打印生效参数（src/lesson04_runtime.cpp:472、include/motion_predictor.hpp:81、configs/lesson05_tracking_hybrid.yaml:115,131）。
4. 证据口径：bench/run_assessment 增加「pose worker 存活」「日志开关」「tracking yaml 哈希」记录；hybrid 全部证据统一标注检测后端 + 解析后的跟踪配置（experiments/bench.py:520-538、run_assessment.sh:13-16）。

P1（提升稳定性/可复现性）
5. 后端健康状态机：连续失败切 opencv/CPU，worker 死亡自动重启并在证据中标记 degraded（pose_inference.cpp:96-117、run_realtime.sh:108-119）。
6. display 默认改 false 或启动时检测 DISPLAY；把 T3 的预览检测/align_pose 真正移出控制线程（main.cpp:229-232,260-261,292-362）。
7. 修复/移除 pose 模式，或在脚本与 README 明确「仅检测」。
8. 消除检测层跨线程静态状态（改为 DetectionContext 或原子量），运行时打印 detection 生效开关（lesson03_detection.cpp:21,114,322,560-561）。

P2（代码卫生）
9. 参数化 25° 安装角/0.22 s 名义提前量/0.10 迟滞等硬编码；清理死常量（kArmorNormalTilt）、死模型（large）、死配置（fire_min_facing/prediction_horizon）。
10. 默认构建打开 lesson04/05/rotation 单测；补齐跟踪/火控回归；training 目标统一 -Wall -Wextra。
11. 日志异步化；ImageDumper 输出 dropped 统计；清理 /tmp 临时配置。

## 附录 C：class_id/confidence 消费者的检索证据

- 全仓库 grep class_id：命中仅 lessons/lesson03_detection.cpp（生成/写回/日志）、src/main.cpp:59,67,316-329（预览/日志）、include/types.hpp（字段定义）、test/lesson04_tracking_test.cpp:24（测试填充）；lessons/lesson04_tracking.cpp:602-605 注释明确「关联不要求 class_id 一致」且代码只用 large_armor（:606）。
- 全仓库 grep confidence：命中仅检测层内部、main.cpp 预览/日志、motion 模型内部置信度；跟踪/瞄准/开火不使用检测 confidence。
- 因此「hybrid 的分类结果影响控制」这一说法在任何代码路径上都找不到支撑；这也是 round22 文档「class_id/confidence 没有消费者」结论的独立复核。
