# 自瞄双模型代码与算法底稿（答辩用）

> **范围**：模型1（OpenCV 传统视觉线）与模型2（Hybrid 神经网络线）的完整链路、关键参数、配置开关、创新实现、负结果与答辩深挖点。
> **仓库/版本**：/home/minsu/RM/hnurmvision_edu，分支 sprint-20261201，HEAD 54560eb（2026-12-01）。**注意**：工作区 src/lesson04_runtime.cpp 存在未提交改动（2026-12-02“旋转关联失败保持”补丁，见 §5.8、§6.2），当前可执行 build/training 的 SHA 为 a29f8919…（补丁后）。答辩若声称“版本=54560eb”，必须同时说明该未提交补丁，否则数字对不上。
> **证据等级**：【实测】=原始日志/JSON/计分面板或复测；【文档】=仓库报告中的数字；【代码】=源码分析；【推断】=无直接证据的推理。文档冲突时以《2026-12-02 双模型考核评估报告》（下称《12-02 评估》）与当前代码为准，冲突处单列（附录 A）。
> **只读声明**：本底稿只阅读仓库，未修改任何源码、配置、权重、数据。

## 0. 一页速查

| 项 | 结论 | 依据 |
|---|---|---|
| 系统一句话 | 60 fps 仿真相机 → ROS2 双线程收图 → 检测前端（纯几何 / 几何+NN）→ IPPE PnP → 关联与跟踪 → 各向异性卡尔曼 + 运动模型库 + 整车旋转模型 → 弹道/提前量 → 火控门控 → DDS 发布 | 代码链路 §1 |
| 双模型关系 | **同一套后端**（PnP/跟踪/滤波/预测/旋转/弹道/火控/发布），只换检测前端。A=纯几何；B=几何为主 + NN 全帧兜底 + 异步编号分类 | 代码、《12-02 评估》§2.2 |
| 模型1 四项 best（本地官方口径） | 近 90.89 / 远 90.90 / 平移 89.41 / 旋转 85.43，加权 88.61 | 【实测】《12-02 评估》§3.6 |
| 模型2 四项 best（同晚同二进制） | 近 91.40 / 远 90.90 / 平移 89.40 / 旋转 80.47，加权 86.97 | 【实测】《12-02 评估》§4.8 |
| 12-02 晚补丁后 | 旋转 A 线 A/B 由 85.93→89.41（best）、84.07→89.03（mean），加权估计 88.8–90.4 | 【实测】《12-02 DPS 方案》§4.3 |
| 处理延迟（旋转） | A：p50 8.52 / p99 16.04 ms；B：p50 9.01 / p99 28.21 ms、57.9 fps | 【实测】《12-02 评估》附录 A.3 |
| 检测覆盖（运行时 det>0） | A：近 100% / 远 95.1% / 平移 89.5% / 旋转 77.0%；B 旋转 96.5% | 【实测】同上 |
| 网络本体 | YOLO26n-pose，640 输入，3 尺度 26 通道，14 类，4 关键点；held-out 旋转 recall 99.08% | 【文档】models/README.md、nn_lab_report §6.1 |
| DPS 物理上限 | 10 Hz 射频 × 10 伤害 = 100 理论；60 fps 帧量化后实际约 91.4–91.9 | 【实测】《12-02 DPS 方案》§1.1 |
| 两条铁律 | ①检测/关联是旋转的瓶颈，不是预测器；②“mAP 更高”不等于“考核 DPS 更高” | 【文档】round24 §5、《12-02 评估》§7.2 |

---

## 1. 系统架构与数据流

### 1.1 端到端阶段表

| # | 阶段 | 函数（file:line） | 输入 → 输出 | 典型耗时 | 失败分支 |
|---|---|---|---|---|---|
| S0 | 仿真渲染/采集 | Daedalus（仓库外）；1440×1080、60 fps、fx=1303.675 | 世界 → /image_raw（rgb8） | 0（渲染在仿真器） | 无输入：read 返回 nullopt，主循环空转，50 ms keepalive 保发 |
| S1 | 收图回调 | lessons/lesson02_io.cpp:76-104 | ROS Image → latest_image_、image_pending_ | µs | 时间基差 >5 s 回退接收时刻（:89-95）；单槽覆盖丢旧帧（:97-102） |
| S2 | 云台反馈回调 | lesson02_io.cpp:107-137 | VisionRecvData → 四元数 poses_（保留约 1 s） | µs | 非有限角/零弹速丢弃（:123-124） |
| S3 | 取一帧 | lesson02_io.cpp:178-319 | 无 → SensorData{image,timestamp,imu_q,bullet_speed} | ≤10 ms 等待（:195） | 反馈过期 500 ms（:210-214）、stamp 重复（:227）、图像年龄 >500 ms 或 <-100 ms（:229-231）、pose_at 插值失败（:232）均整帧丢弃 |
| S4 | 提交处理器 | src/main.cpp:341；src/realtime_processor.cpp:30-38 | SensorData → 单槽 pending_ | µs | 覆盖旧任务并计数 overwritten（:34-37） |
| S5 | 检测入口 | realtime_processor.cpp:132-144 | 图像 → Armor 列表 | — | 无检测返回空；异常在 P 线程捕获后 fail-closed（:366-370） |
| S6 | OpenCV 几何检测 | lessons/lesson03_detection.cpp:671-791 | BGR → Armor 列表 | 1.8–3.1 ms/全帧（离线） | 严格阈值空 → 低阈值兜底（:768-790）或 ROI 兜底（S7） |
| S7 | ROI/旋转槽位低阈值兜底 | realtime_processor.cpp:152-181、182-245 | 图像+预测框 → Armor | +2–4 ms（触发帧） | ROI 空则保留原检测；仅 ≤5 m、>35 ms 未成功时触发 |
| S8 | NN 全帧兜底（仅 B 线） | realtime_processor.cpp:246-325；src/nn_proposal.cpp:103-140 | 图像+槽位预测 → Armor | 同步 +6–8 ms/次（GPU worker 6.0–6.6 ms 中位） | 仅在“几何整帧空 + rotation 连续有效(streak≥5) + pose 后端可用”时进入；否则零行为 |
| S9 | PnP | lessons/lesson04_tracking.cpp:215-307 | 4 物点/像点 → PnpResult（IPPE 双解） | 几十–数百 µs | 无可行候选 → diagnostic 并走 miss（runtime :1056-1062，2026-11-26 修复的 SIGSEGV 点） |
| S10 | 网格精修 LM（可选） | src/lesson04_runtime.cpp:152-263、1064-1108 | PnP 种子 → MeshFit | 0.5–2 ms（10 iter，默认精修所有候选） | 失败 → miss；近距离近似位姿回退默认关（:1088-1101） |
| S11 | 关联/选板/跟踪状态机 | runtime:830-910、911-1391 | Armor + 历史 → Target/TrackingState | 与 S9/S10 合计进入 processing_ms（p50 8.5–9.6 ms） | 关联失败：旋转模型有效则保持并 coast（:884-909），否则 lose 重捕 |
| S12 | 滤波/运动模型/旋转估计 | target_filter.cpp:45-97；motion_predictor.cpp:240-265/519-575/601-655；rotation_model.cpp:140-786 | 观测 → Target{position,velocity,motion,rotation} | 0.2–0.6 ms（运动模型）+ 0.3–1.5 ms（旋转，推断） | 模型被验证拒绝 → 回退匀速；旋转估计无效 → latch 450 ms |
| S13 | 瞄准/弹道/火控 | lessons/lesson05_aiming.cpp:122-267；realtime_processor.cpp:329-364 | Target → Command | ≤30 次弹道迭代（:162）；常规 <100 µs | 无解/时间戳异常 → 返回空 Command（fail-closed，:132-136） |
| S14 | 发布/保发 | src/main.cpp:355-407；lesson02_io.cpp:321-455 | Command → /vision_send_data | 解算完成→发布 9.1 ms p50 / 19.6 p90（历史） | can_control/can_fire 失败 → 发零指令（io:363-378、425-431） |

> 耗时口径：S6 来自 det_lab_report §5.2 离线单帧；S8/S11/S13 的“处理 p50 8.5–9.6 ms”来自《12-02 评估》附录 A.3（含检测+PnP+跟踪+预测+火控）。日志写入发生在 processing_ms 之后（realtime_processor.cpp:371-400），对比延迟时要看 completed_at。

### 1.2 文字流程图

~~~
[Daedalus 60fps] --/image_raw--> (IO spin 线程)
      |  时间戳=header.stamp 映射到 steady（io:80-96）
      v
[主线程 M] read()（≤10ms 等图 + 反馈新鲜度 + pose 插值 + BGR clone）
      | submit(seq, SensorData) 单槽覆盖
      v
[处理器线程 P] ── 每帧 ──
   set_rotation_split_hint / set_global_pairing_hint（旋转帧才开全局配对）
   detect：opencv 几何（严格阈值70 → 低阈值兜底/ROI/旋转槽位ROI）
           或 hybrid：几何 + 异步编号缓存 + （几何空且旋转有效时）NN 全帧兜底
   选板关联（匀速锚点 + 旋转四槽位锚点，门限 100px）→ IPPE PnP → 选解
   → mesh LM 精修（10 iter）→ CENTER 变换 → 量程门限 8m
   → 各向异性 KF（旋转/换板帧只更新不输出）→ MotionBank 验证选模型
   → 整车旋转估计（方位角域 + ω 网格 + 截尾 + 门控 + latch）
   → 命中时刻选板（facing + 0.10 迟滞）→ innovation/短窗测速/状态机
   → lesson05_aiming（旋转模型优先，其次运动模型，再匀速；弹道迭代）
   → 指令低通（静态 αyaw0.30 / 运动 αyaw0.85 / pitch 恒 0.30）
   → shoot 门控（stable_frames≥0、impact_facing≥0.5）→ 写 completed_ 并 notify
      |
      v
[主线程 M] wait_latest（completion-wake）→ 有新结果立刻 write；每个输入帧 republish；
           50ms 无新结果 keepalive(hold, shoot=false)
      |
      v
[IO] can_control（control、输入有效、AUTO_AIM、反馈新鲜、俯仰限位、distance>0）
     can_fire（can_control + allow_fire + previous + gimbal_settled）
     → 填 yaw/pitch(deg)、target_state(0/1/2)、target_distance → publish
~~~

### 1.3 线程模型

| 线程/进程 | 创建位置 | 职责 | 队列策略 |
|---|---|---|---|
| 主线程 M | src/main.cpp:203 | read→submit→等结果→发布→日志→预览 | — |
| IO spin 线程 | lesson02_io.cpp:161-171（SingleThreadedExecutor） | 收图/收云台反馈回调 | 单槽覆盖，新图覆盖旧图 |
| 处理器线程 P | realtime_processor.cpp:25（构造时 thread_） | 检测→PnP→跟踪→预测→瞄准→门控 | 单槽 pending_ 覆盖，overwritten_ 计数 |
| hybrid 分类 worker H | src/hybrid_classifier.cpp:473-478（懒启动） | 对最新一帧候选跑 640 pose + 颜色融合，写 TTL 缓存 | 单槽 job，旧任务被覆盖并计数 |
| ImageDumper 线程 D | src/main.cpp:140（RM_IMAGE_DUMP 时） | JPEG 落盘 | deque 上限 8，满丢最旧 |
| CUDA pose worker（外部进程） | scripts/pose_gpu_server.py；run_realtime.sh 启动 | 640 前向（torch CUDA） | AF_UNIX 同步请求/响应，socket 超时 2 s |
| OpenCV 内部线程池 | main.cpp:204 cv::setNumThreads(2) | 并行加速 | 进程级 |

**锁与唤醒**：latest_image_/poses_ 用 IoContext::mutex_；pending_/completed_ 用 RealtimeProcessor::mutex_ + ready_/completed_cv_；hybrid 缓存用 HybridClassifier::mutex_。检测层还有两个**无锁全局** g_rotation_split_hint 与 g_global_pairing_hint（lesson03_detection.cpp:114-116），预览线程与处理线程可能同时读写（codemap §6 R2，当前代码仍存在）。

### 1.4 时间戳与坐标变换链

| 环节 | 公式/代码 | 说明 |
|---|---|---|
| 图像时间戳 | captured = now − (node.now − header.stamp)（io:80-96） | ROS 时基映射到 steady；差 >5 s 回退接收时刻 |
| 曝光时刻姿态 | pose_at(poses_, timestamp)（pose_history.hpp:12-28） | 要求相邻姿态 ≤0.1 s、外推 ≤30 ms，否则整帧丢弃 |
| 相机→参考系旋转 | R = imu.normalized().toRotationMatrix() * c.camera_to_gimbal（runtime:794） | 相机光学系→IMU 稳定系 |
| 平移 | offset = imu.normalized() * c.camera_to_gimbal_translation（runtime:795） | t_camera2gimbal=[-0.0393,0.0002,0.0930]，枪口原点（simulation.yaml:34-47） |
| 板心位置 | next.position = R * t_center_camera + offset（runtime:1109-1117） | 参考系 x 前/y 左/z 上、相对枪口，单位 m |
| 角度输出 | yaw = atan2(y,x)；pitch = 25° − θ（aiming:257-258） | 25° 为枪口固定安装俯仰（硬编码） |
| 单位换算 | 内部 rad/m；DDS 用 degree（io:420-424） | 唯一换算边界 |

### 1.5 四时刻与延迟补偿

| 时刻 | 定义 | 代码/证据 | 典型量级 |
|---|---|---|---|
| t_obs | 图像曝光时刻（映射到 steady） | SensorData.timestamp（io:80-96、:298） | 0 基准 |
| t_calc | 本帧解算时刻；image_age = t_calc − t_obs | aiming:125 | image_age p50 35–40 ms、p99 53–66 ms（A 线；《12-02 评估》A.3） |
| t_fire | 指令发布 + 云台到位 + 仿真器击发 | io:408-442 发布；fire_control.hpp:19-32 到位判据 | 解算完成→发布 9.1 ms p50 / 19.6 p90（历史 round22） |
| t_hit | t_fire + 弹道飞行时间 flight | aiming:23、:264 | 4.5 m / 25 m/s 约 0.19 s |

**提前量公式（当前代码）**

- 通用：dt = image_age + aim_lead(5 ms) + aim_lead_bias(45 ms)；命中时刻 = t_calc + dt + flight_time（aiming:125-129、:165-166）。
- 旋转专用：from_anchor = (t_calc − rotation.anchor_t) + (aim_lead + lead_bias + flight) + 25 ms（aiming:172-175；RM_ROT_ANCHOR_MODE=obs 默认，legacy 回退）。
- 为什么是 45 ms：平移靶 395 发回归得弹着横向偏移 = 0.0473·v + 0.004，等效“少给 47 ms”，加 +45 ms 后斜率降到 0.0056（round13 §6.7.2）。物理解释是图像时间戳偏新导致 image_age 被低估。
- 为什么旋转另加 25 ms：锚定修正后切向偏差从 −1.46 cm 变 −0.25→+0.25 cm，绝对误差 p50 2.14→1.58 cm（round24 §2.1；《12-02 DPS 方案》§4.3）。
- 总提前量：约 0.29 s 对应 2 rad/s 下 33°（rot_lab §1.5）。
- 未补偿项：解算→发布 9–20 ms 未显式进 image_age，被 +45 ms 偏置吸收；换机/换曝光需重标（《12-02 评估》§6.8 第 3 条）。

### 1.6 架构层结论

单帧同步感知 + 异步发布；三个单槽覆盖队列意味着“一处变慢就丢帧而不是排队”；检测层 hint 是无锁全局，其余状态都在 TrackingState 内。

## 2. 模型1（OpenCV 传统视觉线）全链路

### 2.1 预处理与差分

- 输入 CV_8UC3（BGR）；split 后取 **B−R** 与 **R−B** 两个差分图（lesson03_detection.cpp:689-692），阈值 70（RM_LIGHTBAR_THRESHOLD 可配，:684-688）；差分图只算一次，严格/兜底/ROI 路径共用（:677）。
- 为什么用差分：LED 是单色高亮，通道差天然区分红蓝并压掉灰度背景；仿真零畸变，不做去畸变（内参见 simulation.yaml:28-32）。无高斯/形态学，形态学被“长宽比+方向”门限替代以减少全图遍历。

### 2.2 灯条提取

| 步骤 | 参数/判据 | 位置 |
|---|---|---|
| 轮廓→minAreaRect | RETR_EXTERNAL，length=max(w,h)、width=min(w,h) | :406-412 |
| 面积 | 严格路径 area=contourArea；兜底路径允许 area=max(area,length*width)，width<1 时用 bbox 短边 | :415-425 |
| 门限 | area≥8 px²、length≥6 px、width≥1 px、长宽比 2.6–35 | :498-500 |
| 方向 | 单位方向指“下”，direction.y≥0.866（与竖直夹角 ≤30°） | :506-509 |
| 端点初值 | center ± direction*length/2 | :510-511 |
| 亚像素精修（默认关） | 沿长轴 0.25 px 步长取 1D 剖面，50% 交点；失败回退 | :516-525；lightbar_refine.cpp:82-217 |
| 粘连再分割（默认关） | 长宽比<2.6 且宽≥4、面积≥40 时，双峰/谷 v2 或高阈值 130 再二值化 | :435-497；lightbar_refine.cpp:99-101 |

**长宽比下限为什么是 2.6**：>55° 侧视时同侧两条灯条被辉光粘成 10–20 px 宽、长宽比 1.6–2.5 的块，被当成灯条后会把正确配对吃掉，造成旋转靶 200–300 ms 无检测（注释 :426-434；提交 c873164）。**亚像素为什么默认关**：合成图端点误差可降 3–6 倍，但仿真“平顶+辉光”使 50% 交点系统性外移，闭环旋转 −6、平移 −13~16、打车身翻倍（lightbar_subpixel §6.1）。

### 2.3 灯条配对与装甲板候选

| 判据 | 阈值 | 作用 |
|---|---|---|
| 颜色一致 | left.color == right.color | 红/蓝分开配对 |
| 长度比 | min/max ≥ 0.5 | 排除长短悬殊 |
| 横向比例 horizontal | 1.2–4.5 | 灯条中心距/平均灯条长 |
| 竖向错位 vertical | ≤0.5 | 两灯条基本共线 |
| 方向对齐 alignment | ≥0.906（约 ±25°） | 平行度 |

- 四角 = {left.top, right.top, right.bottom, left.bottom}（:552）；large=horizontal>3.2（:553）；置信度 = length_ratio·alignment·(1−vertical)（:583）。
- **跨板伪配对抑制（两层）**：①max_bar_ratio=3.0，且**只在平均灯条长度 ≥14 px 时生效**（:567-570）——6 m 远靶灯条 11–13 px、1 px 宽，长度被削短会把真板 bar_h 抬到 3.0–3.6，硬门限会误杀真板（注释 :559-566：远静止空检 0.8%→29.5%、开火率 98.5%→43.8%）；②大板候选一律拒绝（:574），因为三个考核靶全是小板，跨板伪配对（3.4–3.8）正好落进“大板”。
- **配对顺序**：默认按几何置信度降序（:590-597）；prefer_adjacent=true（按横向比例最小优先）被关闭：3 m 静止靶相邻板内侧灯条间距 0.075 m 比同板还近，先配“最近”会把正面板拆散、开火率掉到 20%（types.hpp:41-45）。
- **全局最优配对（旋转专属，默认开）**：select_pairs_global（:317-400）把“灯条互斥”建模成最大权匹配，权值 = confidence−0.45（:304-312、:324-325）；n≤18 用子集 DP 精确解（:319、:343-372），n>18 回退贪心（:328-342）；总闸 = RM_PAIR_GLOBAL（默认 1）与运行时 hint（:294-300），hint 由“rotation.valid 或 last_rotation 0.5 s latch”决定（realtime_processor.cpp:137-143），**静止/平移帧完全走旧贪心，结构性无回归**。
- 证据：离线旋转误检率 24.14%→1.38%、近静止 47.85%→0（det_lab §5.1）；闭环旋转 best/mean 73.05/71.04→79.40/77.84、命中率 94.08%→99.68%、Δbest+6.34/Δmean+6.80（round24 §2.4，两轮一致）。**冲突**：det_lab §0/§6 引用的 +8.01/+9.58 是更早批次，与归档矩阵不一致，以 round24 为准（附录 A）。

### 2.4 角点/网格精修（LM）

- PnP 物点是 YAML 中“虚拟灯条端点平面”：small ±0.0629×±0.0298 m（lesson05_tracking.yaml:26-57）、large ±0.1104 m（:58-88）；IPPE 要求物点共面（tracking_state.hpp:17-18）。
- 网格精修（runtime:152-263）：PnP 位姿为种子 → 真实灯条 3D 网格投影 → minAreaRect 复现端点 → 残差 = 8 维角点 + 2 维安装先验（模型 x 轴水平、法线 z 期望 −0.2588，权重 20 px 硬编码，:210-218）；数值雅可比 1e-4、λ 0.01、LM 阻尼、最多 mesh_refine_max_iterations（YAML 10，头文件默认 20，:226-256）；接受条件重投影 RMSE ≤3 px（:1088）。
- 设计原因：minAreaRect 的 AABB 端点只是灯条近似，真实板面是 3D 网格；精修把角点观测与板几何绑定。代价是默认对所有候选做 LM（selected_only=false，:1078-1087），是 processing p50 的主要可调项。
- 证据：12-01 迭代 20→10，四项不降、旋转 mean 76.87→79.35/best 77.55→82.44，处理 p50 17→10–11 ms（sprint §2）。11-27 曾有“mesh10 旋转 −5.9”，那是在全局配对默认开启**之前**，代码组合变了结论翻转（《12-02 评估》§6.8 第 4 条）。

### 2.5 PnP：IPPE 双候选与选解

| 步骤 | 实现 | 位置 |
|---|---|---|
| 求解 | solvePnPGeneric(..., SOLVEPNP_IPPE) 返回 2 解 | lesson04_tracking.cpp:238-239 |
| 候选校验 | 有限性、正深度、Rodrigues 正交、逐点投影、重投影 RMSE | :137-213 |
| 可选迭代解 | include_iterative 时并入 SOLVEPNP_ITERATIVE 第 3 解 | :256-262 |
| 双解判定 | 旋转差 ≤1e-6 且平移差 ≤1e-9 视为数值重合，否则 MultipleUnresolved | :289-301 |
| 选解评分 | RMSE + 1.0·abs(n_z−(−0.2588)) + （上一位姿接近时）0.02·平移差 | runtime:928-957 |
| 联合支解（默认关） | 泄漏积分 decay0.85/limit4.0、换板>60° 重置、margin 2 px、切换 0.5 | runtime:962-1054；tracking_state.hpp:104-110 |
| CENTER 变换 | camera_from_center = camera_from_marker·B^T；t = t_marker−R·c | lesson04_tracking.cpp:309-319 |
| 量程门限 | 观测位置范数 >8 m 丢弃 | runtime:1120-1126 |

- **为什么 IPPE 不迭代**：平面 4 点有解析双解，无需初值、耗时稳定；迭代法离线距离精度等价（tracking_state.hpp:44-47），差别在斜视 yaw 二义性。联合支解离线错支 19–22%→2–3%、yaw p90 61–140°→1.6–5.6°，但闭环旋转 42.8→40.3（换板破坏时序假设），故**默认关、保留代码**（《12-02 评估》§6.3；yaml:223-228）。
- 先验 −0.2588=sin(−15°)：板外法线向上倾 15°，1 px 软约束折中重投影与物理合理。
- 失败行为：候选全空/全超残差 → diagnostic + miss（runtime:1056-1062）；这里就是 2026-11-26 P0 空指针崩溃的修复点（bloom=0.5 可 100% 复现 SIGSEGV）。

### 2.6 关联与选板

- **两遍选板**（runtime:830-910）：第 0 遍锁定：锚点 0=匀速预测投影，旋转有效时再加 4 个槽位预测（共 5 个，:836-851）；第 1 遍从图像中心重捕（:853-855）。门限 association_gate_px=100（yaml:5），只要求大/小一致、不要求 class_id（:862-867）。
- 防伪候选：RM_REJECT_FAKE_ARMOR 默认关，开启时未锁定且 conf<0.5、bar_h<1.8 被拒（:816-819、:860-861）。
- **关联失败（2026-12-02 补丁）**：旋转有效+物理包线合理+运动类型兼容+距上次观测 ≤0.40 s 时不 lose，改走 miss()（旋转 coast）；否则 lose+重捕（:884-909）。
- **选板迟滞**：0.22 s 名义提前 + lookahead（YAML 0）选 facing 最大槽位；当前槽位 facing >best−0.10（约 6°）则保持（:1247-1263）。lookahead 曾设 30 ms，实测打车身 5–8→14–16 发，回 0（yaml:219-222）。
- 证据：多槽位 rotation_used 71.2%→73.0%、控制占空 +0.7 pt（round24 §2.2）；关联保持补丁控制占空 92.1%→98.3%、中断 4.3→1.06 s、Δbest+3.48/Δmean+4.97、命中率 99.1%→99.9%（《12-02 DPS 方案》§4.3）。

### 2.7 跟踪状态机

| 参数 | 值 | 说明 |
|---|---|---|
| TrackPhase | Lost/Detecting/Tracking/TempLost | tracking_state.hpp:132 |
| confirm_frames | YAML 2（头文件默认 3） | 确认帧数（yaml:13；runtime:1370-1371） |
| temp_lost_s / max_gap_s | 0.3 / 0.4 | 超时 lose（yaml:11、:10；runtime:783-789） |
| coast_ms / static / rotation | 50 / 100 / 120 | 三档外推（yaml:130、:151、:137） |
| velocity_window_s | 0.08 | 短窗最小二乘测速（yaml:12） |
| max_speed_mps / max_target_range_m | 8 / 8.0 m | 速度与量程门限（yaml:6、:9） |

- **coast 语义**（runtime:70-131）：Tracking 且速度有效且 gap≤coast 时用模型（旋转用槽位）预测位置，置 observed=true 但**不更新 last_seen**；coast 成功分支直接 return，stable_frames=0 在函数末尾才执行（codemap R6 仍成立），所以 coast 帧沿用上一帧 stable_frames，可能继续请求开火。
- **短窗测速**：history ≥3 样本且跨度 ≥30 ms 才算有效（runtime:1307-1333），否则清零。
- **innovation**：沿视线深度跳变 >0.5 m（旋转槽位可豁免）或横向 across/dt > max_speed 才重捕（:1270-1295）；距离噪声全在视线方向，三维判据会每秒误判 2 次、把正弦窗反复清零（注释 :1278-1281）。
- 滤波器：各向异性 KF（target_filter.cpp:45-97）；旋转/换板帧只 update 不输出（runtime:1204-1217），避免把换板 0.2–0.4 m 跳变平滑成“两块板之间”（曾使旋转估计器有效率 98%→33%、0 发，round13 §6.6.1）。

### 2.8 运动模型库

- 四种模型：Linear（窗 0.10 s，兜底）、Quadratic（0.35 s）、Sinusoid（2.6 s，需 history_ms≥2600）、Turret（0.65 s，默认关）。
- **在线选择**（motion_predictor.cpp:519-575、601-655）：每 2 帧对 4 模型拟合，用“h=200 ms 前数据预测当前观测”的横向+竖直误差做 EMA（α=0.35）；采用条件 = 误差 ≤80 mm **且** <0.8×匀速；20% 相对滞回防逐帧切换；最终护栏“0.2 s 预测偏离当前 >1 m 回退匀速”（:639-650）。换板 discontinuity 使二次/正弦作废（:374-377）。
- 证据：平移正弦验证误差 ~1 cm vs 匀速 4.5 cm（yaml:96-97；《12-02 评估》§6.5）；放宽“保持已选模型”阈值使平移 69.0%→66.2%（已回退，round13 §6.6.2）；模型速度接 velocity_valid 会换板抢射（part2b §4），所以模型只用于命中预测（runtime:1362-1366）。

### 2.9 整车旋转模型（核心创新，机制见 §5.4）

- 状态：转轴 C、半径 R（nominal 0.21）、ω、相位 φ、四槽位高度（rotation_model.hpp:113-134）；观测用板心位置+板法线（法线只用于门控/朝向，不直接当相位）。
- 拟合：方位角域 sin(φ)=Δ·d0/R（rotation_model.cpp:239-257）→ ω 网格搜索（±方向、步长 0.5，:339-417）→ 4 轮截尾 LS（:419-497）→ 门限（phase_residual≤8°、横向跨度≥60 mm、|横向|≤1.25R、法线方位角跨度≥18°、|ω|∈[0.8,9]）。
- W5 预筛（YAML 开启）：距离一致性 1.0 m、圆内一致性 1.05R、连续越界 ≤10 帧（:172-337；yaml:173-188）。latch：估计偶发无效时沿用最近有效估计并按 ω 外推，最长 450 ms（runtime:1233-1246）。

### 2.10 预测/弹道/火控/发布

- 瞄准优先级（aiming:162-198）：旋转 valid → 四槽位命中时刻位置/朝向；否则运动模型（偏离匀速 >0.8 m 拒绝）；否则匀速。
- 弹道：重力+迭代飞行时间，≤30 次、收敛 1 ms（aiming:162、:253-264）；弹速每帧取反馈（io:301-302）；阻力 RK4 已实现但默认关（RM_BALLISTIC_DRAG，:232-251），因仿真 aerodynamics.enabled=false。
- 距离 EMA α=0.22（runtime:1133-1138）、高度 EMA α=0.25（:1139-1143）、竖直偏置 32 mm（yaml:207；aiming:228）。
- 火控：gimbal_settled 比较实测云台与本帧指令（yaw 0.016、pitch 0.007 rad）+指令跳变 0.05（fire_control.hpp:19-32；simulation.yaml:7-9）；can_control/can_fire 在 IO 层把关（io:363-378）。
- 发布：completion-wake + 每输入帧 republish + 50 ms keepalive（hold、shoot=false）（main:343-407）。

### 2.11 失败行为汇总

| 触发 | 行为 | 位置 |
|---|---|---|
| 严格阈值整帧空 | 低阈值 40 兜底（连续 12 帧）或 B-fast（默认关） | detection:768-790、714-736 |
| 整帧空+已锁定+≤5 m+>35 ms | ROI 低阈值重检（margin=max(28,w/2)） | realtime_processor.cpp:152-181 |
| 旋转 Lost/空检+latch 合理 | 槽位预测 ROI 重检（half=clamp(2×板宽,48,160)） | realtime_processor.cpp:182-245 |
| PnP 无候选 | diagnostic + miss（不再空指针） | runtime:1056-1062 |
| mesh 拒绝 | 近距离可回退近似位姿（默认关），否则 miss | runtime:1088-1101 |
| 关联失败 | 旋转守卫通过→保持+coast；否则 lose+重捕 | runtime:884-909 |
| innovation 超限 | lose + reacquire | runtime:1270-1295 |
| 检测/跟踪异常 | 清空 command（fail-closed） | realtime_processor.cpp:366-370 |
| 结果过期 >150 ms | 不发布；50 ms 后 keepalive | main:355、:395-407 |

## 3. 模型2（Hybrid 神经网络线）

### 3.1 定位声明（答辩必须先讲清）

**模型2 = 几何检测为主 + NN 兜底/分类，不是纯端到端。** 控制链路里 NN 只出现在两处：

1. **异步编号/颜色分类**：对几何检测出的候选裁图 → 640 pose → 只读“数字”，队伍颜色用灯条实测 B−R 融合（hybrid_classifier.cpp:130-158、214-217）；结果写 TTL 缓存供后续帧回填，**控制路径不等待**（:409-430）。class_id/confidence 在关联/选板/开火中**没有任何消费者**（hybrid_classifier.hpp:10-27；runtime:862-867 只比较 large/small），只影响预览与日志。
2. **全帧/ROI 关键点兜底**：只有当“几何整帧为空 + 已有跟踪 + 整车旋转模型连续有效（rotation_streak≥5）+ pose 后端可用”时，同步调用网络，把结果当作普通 Armor 喂进同一套 PnP/跟踪门限（realtime_processor.cpp:246-325；nn_proposal.cpp:103-140）。

因此“mAP/recall”与“考核 DPS”之间隔着整条控制链（原因见 §3.7）。

### 3.2 网络契约（不可改，C++ 端按此解码）

| 项 | 值 | 依据 |
|---|---|---|
| 结构 | YOLO26n-pose（ultralytics Pose26 头），363 层、2,707,908 参数、6.4 GFLOPs（fuse 后 2,449,494 / 5.6 GFLOPs） | 《12-02 评估》§4.1 |
| 输入 | 1×3×640×640，letterbox pad 114、RGB、/255 | models/README.md:23 |
| 输出 | 3 尺度 80/40/20，每格 1×26×S×S = 4 box 距离 + 14 类概率 + 8 关键点原始坐标 | models/README.md:24；nn_proposal.cpp:24-26 |
| 类别 | 14 类 = 7 标签×2 颜色（B1–B5/BO/BS、R1–R5/RO/RS） | models/README.md:26 |
| 关键点 | 4 点，训练标签顺序 **TL,BL,BR,TR**；解码 (raw+grid+0.5)×stride；C++ 按 {0,3,2,1} 转成 TL/TR/BR/BL | nn_proposal.cpp:52-60、56-57；models/*.json |
| 后处理 | per-class NMS 0.45 + 几何门限（高≥2 px、宽高比 1.2–6.0、凸、面积≥4 px²） | nn_proposal.cpp:69-73、82-95 |
| 权重 | final_v3 主（real Pose mAP50 0.725、仿真 held-out 99.08%）；mixed_v1 真实域回退（0.780） | models/README.md:12-17、43-45 |

- 解码细节：box 用 ltrb 距离（stride 单位），class 概率图内已 sigmoid，关键点为 raw 偏移；3 尺度 stride 分别是 8/16/32（pose_inference.cpp:59-64、:121）。
- ONNX 与 torch 数值差 <1.6e-4（round24 §3.1）。

### 3.3 训练数据/域/指标（含已发现缺陷）

| 阶段 | 数据 | epoch | 真实域 Pose mAP50 | 仿真域 auto-gen | 备注 |
|---|---|---:|---:|---:|---|
| 原课程权重 best.pt（e21b731f） | 真实域 | — | 0.756 | 0.207（全量 recall 2.51%） | 仿真域几乎不可用 |
| sim_only_v3 | auto-gen 897/117 | 30 | **0.012–0.065** | 0.970@23→0.955@30 | 灾难性遗忘 |
| mixed_v1 | real 2048 + sim 897 | 21/30（早停） | **0.780** | 0.687 | 真实域安全回退 |
| final_v3（主交付） | real 2048 + 全帧 6238 + crop 4200 | 6/8（第 7 epoch 被 kill） | 0.725 | — | 仿真考核域专精 |

- **held-out（后 20% 时间、无泄漏、IoU≥0.5、conf 0.25、全帧 640）**：旋转 4.2 m recall **99.08%**（431/435）、角点 mean/p50/p90 = 1.91/1.67/3.35 px；远静止 5.6 m 100%（0.97/0.94/1.36 px）；平移/近静止 100%（1.5 px 级）（nn_lab_report §6.1；《12-02 评估》§4.4）。
- 分桶：旋转偏角 0–30/30–60/60–90° = 99.5%/100%/99.2%；距离 3–6 m 全部 ≈99.7–100%（nn_lab_report §6.2）。
- **缺陷 1（数据截断）**：final_v3 的 fraction=0.65 在 ultralytics 8.4.172 里按文件名排序取前缀，实际只训练 6785 张 = 4200 crop + 2048 real + 仅 536 张 rotation 全帧；static_near/far/translation 的全帧样本（共 3126 张）**未进入训练**（《12-02 评估》§4.2）。
- **缺陷 2（无验证监控）**：val=false，results.csv 的 val 指标全 0，训练中无 held-out 监控，无法从曲线判断过拟合；训练 loss 仍在下降（box 1.705→1.169、pose 1.078→0.815、cls 1.420→0.950），属“未收敛但目标域够用”。
- **缺陷 3（真实域标签）**：box 与 4 关键点 bbox 的 IoU 中位 0.484、55.5% 样本 <0.5；约 13.5% 样本关键点顺序与 TL,BL,BR,TR 约定不一致（首边水平）；8 行越界（《12-02 评估》§4.2）。
- 口径更正：nn_lab 的“opencv 丢检子集 97.03%”取自后 80% 帧（混入 75% 训练帧），只能算混合口径；纯 held-out 旋转 recall 是 99.08%。

### 3.4 部署：CUDA worker 与 CPU ONNX

| 路径 | 实现 | 实测 |
|---|---|---|
| PyTorch CUDA worker（生产） | scripts/pose_gpu_server.py：AF_UNIX，RMP1 请求 / RMR1 响应，固定 1×3×640×640 float32；启动即写 ready.json（含 weights_sha256、heads、pid）；monkey-patch Pose26 头输出 raw 26 通道 | 单次服务端 6.0–6.6 ms（live 中位）；端到端 blob 2.8 + socket 0.4 + 服务端 5.5 ≈ 8.4 ms（文档实测） |
| CPU ONNX（回退） | pose_inference.cpp:111-121 cv::dnn 读 ONNX、DNN_BACKEND_OPENCV + DNN_TARGET_CPU，按 stride8/16/32 取输出 | 640 前向 **150 ms**（6.7 fps），闭环不可用（《12-02 评估》§4.5） |
| 后端选择 | RM_POSE_SOCKET 优先；否则 RM_POSE_MODEL 指向可读 ONNX；两者都没有 → pose_backend_configured()=false（pose_inference.cpp:125-136） | 启动配置错误不会被静默吞掉（hybrid 保留 fail-closed 语义） |

- 安全设计：socket 收发超时 2 s（pose_inference.cpp:32-34）；连接对象与 ONNX 网络**故意泄露**为进程级单例，避免异步 worker 与静态析构顺序竞态（:100-118）。
- CUDA worker 启动断言：Pose26、reg_max==1、nc==14、kpt_shape==(4,2)（pose_gpu_server.py:60）；CUDA 不可用直接抛错，不静默降级 CPU（:50-51）。

### 3.5 异步分类（W4）

- 控制路径：先跑几何（hybrid_classifier.cpp:353-357）→ 查 TTL 缓存（verified 2 s / rejected 300 ms，:29-30、:377-395）→ 未命中且颜色已知则投递后台单槽任务（:409-430）→ **立即返回几何结果**。缓存命中时回填 class_id/confidence（:380-392）。
- worker：对最新一帧的候选跑多尺度 crop（默认 3.75/7.0/9.5/6.0，hybrid_classifier.hpp:37），每帧预算 3 次 detect_pose、min_conf 0.55、margin 0.10（:34-36）；网络只投数字，颜色由实测 |B−R|≥25 决定（:155-157、:214-217）；重叠 <0.5 或尺寸不合理直接拒绝（:206-211）。
- 同步回退：RM_HYBRID_ASYNC=0（或 simulation.yaml detection.hybrid_async=false）时在控制线程立即推理，行为与改动前一致（:442-470）；异常向上抛。
- 证据：异步化后 hybrid 远静止 +2.44、平移 +1.78、旋转 +2.71 mean DPS，p99 尾延迟 −57~−94 ms（《12-02 评估》§4.7）。但 class_id 无消费者，所以这部分收益来自“控制线程不再被推理阻塞”，不是“分类更准”。

### 3.6 NN 全帧兜底与融合

- 触发门控（realtime_processor.cpp:246-266）：result->armors 为空 且 target 存在 且 target->rotation.valid 且 rotation_streak≥5 且 phase≠Lost 且 nn_pose_available()。这些条件缺一不可，非旋转场景**结构性零行为变化**。
- 两种模式（RM_NN_FALLBACK_MODE）：full（默认）整帧 640；roi 只对“最正对的前 2 个预测槽位”裁 ROI（:297-303），ROI 边长 half=clamp(2×板宽 px,48,160)（:212-213、:279-280）。
- 融合门控：full 模式只保留板心落在“预测槽位像素门”内的检测，门 = 2.5 板宽夹 40–120 px（:309-319）；随后仍走同一套 PnP/跟踪/门限，不做特殊后处理。
- 为什么只开旋转：早期对“任意丢检帧”都跑全帧网络，网络在静止/平移靶上额外检出侧板/背景，喂给旋转估计器后伪造出圆周运动 → 假 rotation_used 与反复重捕（hybrid 远静止 generation 95 次、命中率 38%，round24 §0.3）。现在的门控把“网络观测”限制在模型预测的位置，网络不可能再喂出伪旋转。
- 实测触发率：live 旋转约 900+ 次/2 attempts ≈ 20+/s（约 1/3 帧）。

### 3.7 同步/延迟代价、真实域回退与结论

| 维度 | 数据 | 来源 |
|---|---|---|
| 延迟代价 | B 旋转处理 p95 20.14 / p99 28.21 ms（A 13.40/16.04），帧率 57.9（A 59.8），图像年龄 p99 66.3（A 52.7） | 【实测】《12-02 评估》A.3 |
| 检测覆盖收益 | B 旋转 det>0 96.5% vs A 77.0%，但 observed 92.9% vs 93.8%、control 90.3% vs 91.4% | 同上 |
| 闭环 DPS | 同晚 A 旋转 85.43，B 80.47（−4.96）；加权 A 88.61 vs B 86.97 | 同上 |
| Round24 配对 A/B | NN 兜底 rotating Δbest +3.47 / Δmean +1.12，一轮正一轮负（噪声量级） | round24 §3.2 |
| 真实域回退 | final_v3 real 0.725 → 需要真实域时用 mixed_v1（0.780） | models/README.md:99 |
| 触发率依赖 | 触发率低（静止/平移）成本可忽略；触发率高（旋转）成本转负 | 《12-02 评估》§7.2 |

**结论（答辩口径）**：模型2 的检测层是真实可用的（仿真域 99%+ 召回、角点 1–2 px），且接入做了“结构性无回归”；但它的净 DPS 贡献在 −5~+3 之间波动，因为瓶颈是控制占空/关联/延迟，而 NN 兜底恰好增加延迟。**“mAP 更高 ≠ 考核 DPS 更高”在本项目被同晚同二进制数据完整证实**（A 88.61 vs B 86.97）。

---

## 4. 配置与开关表

### 4.1 主跟踪配置 configs/lesson05_tracking.yaml（答辩默认口径）

| 段 | 键 = 值 | 作用/备注 |
|---|---|---|
| 顶层 | prediction_horizon_ms=250 | **控制链不消费**，仅预览/demo（main:455-458） |
| | reprojection_limit_px=3.0 | PnP/mesh 残差门限 |
| | association_gate_px=100 | 关联门限 |
| | max_speed_mps=8 / max_target_range_m=8.0 | 速度上限 / 量程门限 |
| | max_gap_s=0.4 / temp_lost_s=0.3 / velocity_window_s=0.08 | 状态机与测速窗 |
| | confirm_frames=2 | 确认帧数 |
| | aim_lead_ms=5 / fire_stable_frames=0 | 链路提前量 / 开火质量门控（0=不门控） |
| | expected_model_normal_z=−0.258819 / normal_prior_weight_px=1.0 | PnP 法线先验 |
| | mesh_refinement_enabled=true / mesh_refine_max_iterations=10 | 网格精修（12-01 起 10） |
| 模型 | models.small/large（虚拟灯条端点、CENTER 变换、SHA） | PnP 物点与 mesh 网格（:26-89） |
| motion_model | enabled=true、sinusoid_window_ms=2600、history_ms=2600、validation_horizon_ms=200、max_error_mm=80、smooth_range=true、turret=false | 运动模型库（:98-126） |
| coast | coast_ms=50、coast_static_ms=100、coast_rotation_ms=120 | 三档外推（:130、:137、:151） |
| target_filter | lateral 20 mm、depth 350 mm、accel_psd 3.0、max_gap 300 ms、lateral_outlier 80 mm | 各向异性 KF（:141-146） |
| lateral_model | enabled=false、window 1200 ms、max_residual 60 mm | 横向正弦（默认关，:155-157） |
| rotation_model | enabled=true、window 1200、min_window 350、min_samples 8、nominal_radius 0.21、min_rate 0.8、max_rate 9.0、min_lateral_span 60 mm、max_phase_residual 8°、depth_dev 1000、phase_ratio 1.05、outlier_run 10、latch 450 | 整车旋转（:163-202） |
| aim | aim_vertical_bias_mm=32、aim_lead_bias_ms=45、aim_slot_hysteresis=0.10、aim_slot_lookahead_ms=0、pnp_joint_selection=false、fire_min_facing=0.5 | 瞄准/选板/门控（:204-232） |

### 4.2 configs/simulation.yaml（IO/相机/火控）

| 键 | 值 | 说明 |
|---|---|---|
| display | true | 需要 X11；无头现场会 namedWindow 抛异常（codemap R15） |
| allow_fire | false | 仓库默认不开火；脚本在临时副本里改 true |
| fire_tolerance_rad / fire_pitch_tolerance_rad / fire_command_jump_rad | 0.016 / 0.007 / 0.05 | 云台到位容差（yaw 半宽大、pitch 更严） |
| detection.max_bar_ratio / prefer_adjacent | 3.0 / false | 跨板伪配对策略 |
| detection.lightbar_subpixel / split_merged_bars | false / false | 两个负结果开关，默认关 |
| camera_matrix / distortion | fx=fy=1303.675、cx=720、cy=540、零畸变 | 仿真内参 |
| R_camera2gimbal / t_camera2gimbal | 25° 安装 / [−0.0393,0.0002,0.0930] | 枪口原点，历史最大坑（置零 4.5 m 0 命中） |

### 4.3 环境变量开关（在线路径，答辩重点）

| 变量 | 默认 | 作用/位置 |
|---|---|---|
| RM_DETECTOR | opencv | opencv/pose/hybrid（detection:985-990） |
| RM_TRACKING_CONFIG | configs/lesson04.yaml | **不设就用 lesson04.yaml**，与所有脚本口径不一致（realtime_processor:18-19） |
| RM_PUBLISH_WAKE / _REPUBLISH / _REPUBLISH_MS / _WAIT_MS / _KEEPALIVE / _RATE_HZ | 1/1/1ms/50/50ms hold/0 | 发布链路（main:247-303） |
| RM_ROT_ANCHOR_MODE / RM_ROT_LEAD_MS | obs / 25 | 旋转锚定与专属提前量（aiming:152-159） |
| RM_MULTISLOT_ASSOC | 1 | 四槽位多锚点关联（runtime:806-809） |
| RM_ROT_ASSOC_KEEP / RM_ROT_COAST_MS | 1 / 0 | 关联失败保持 + coast 覆盖（runtime:81-86、:886-889） |
| RM_ROT_VEL_BYPASS / RM_ROT_DEPTH_REACQ | 1 / 1 | 换板首帧切向速度 / 深度跳变豁免（runtime:1161-1168） |
| RM_ROTATION_ROBUST_OUTLIER | 1 | 旋转鲁棒越界剔除（rotation_model.cpp:107） |
| RM_ROTATION_MAD_REFIT / _OMEGA_STEP / _WEIGHTED / _PER_SLOT / _UNSEEN_HEIGHT / _NORMAL_TILT | 0/0.5/0/0/0/0 | W7 离线 A/B 开关（默认关） |
| RM_PAIR_GLOBAL / RM_ARMOR_RATIO_MAX / RM_ARMOR_SIZE_POLICY | 1 / 由 YAML / — | 配对策略（detection:294-300、:969-981） |
| RM_LIGHTBAR_THRESHOLD / RM_FAR_RECOVERY / _FRAMES | 70 / 1 / 12 | 检测阈值与远距兜底（detection:684-688、:768-784） |
| RM_LIGHTBAR_SUBPIXEL / RM_SPLIT_MERGED(_V2) / RM_LOCAL_THRESHOLD(_FAST) | 0/0/0 | 已验证退化或待验的检测开关 |
| RM_MESH_REFINEMENT / _MAX_ITERATIONS / _CANDIDATES / _SKIP_FRAMES | 由 YAML | mesh 预算（runtime:489-497） |
| RM_TARGET_FILTER | 1 | 0=旧“原始观测+短窗差分”链路（runtime:1198-1201） |
| RM_ROI_LOST / RM_NN_FALLBACK / RM_NN_FALLBACK_MODE | 1 / 1 / full | 旋转 ROI 恢复 / NN 兜底（realtime_processor:188-262） |
| RM_BALLISTIC_DRAG / _CD / _MASS_KG / _DIAMETER_M | 0/0.47/0.0032/0.017 | 阻力弹道（默认关；打开 10–50 ms/帧） |
| RM_PREVIEW_FPS / RM_PREVIEW_REUSE | 60 / 1 | 预览（现场轻载建议 15） |

### 4.4 死配置/未接线/半死清单（答辩被问“这个参数有用吗”时用）

| 类别 | 项 | 事实 |
|---|---|---|
| 死门控（阈值恒真） | fire_min_facing=0.5 | 四槽位 90° 间隔，“最正对”板 facing≥cos45°≈0.707，迟滞 0.10 放宽后仍 ≥0.607 > 0.5 → 门控恒过；真正限制开火的是火控容差与云台到位（codemap R8；《12-02 评估》§6.5） |
| 半死（控制链不消费） | prediction_horizon_ms | 仅预览/demo（main:455-458） |
| 默认不可达 | pnp_joint_selection + branch margin | 默认 false，整段不执行（yaml:223-228） |
| 默认不可达 | lateral_model_* | 默认 false（yaml:155-157） |
| 默认不可达 | motion_model.turret | 默认 false，Turret 拟合永不执行（yaml:126） |
| 半死 | target_filter.accel_psd / max_gap / lateral_outlier | 滤波器速度输出被随后的短窗最小二乘覆盖（runtime:1307-1333），这些参数只影响位置平滑，调“速度”无效（codemap R5 仍成立） |
| 默认策略下死代码 | models.large / large_armor | max_bar_ratio>0 时大板候选在检测层被 continue（detection:574） |
| 完全未接线 | mounting_constraint_weight_px | mesh 法向权重硬编码 20（runtime:210-218） |
| 完全未接线 | continuous_association | 无 YAML/env 入口（tracking_state.hpp:169） |
| 完全未接线 | MotionBank 的 linear_window_s / turret_window_s / linear_improvement | 无入口（motion_predictor.hpp:88-98） |
| 完全未接线 | RotationParameters.radius_min/max | 无入口（rotation_model.hpp:45-46，代码 clamp 用） |
| 死字段 | max_normal_radial_angle_rad | 声明但 .cpp 从未使用（rotation_model.hpp:51） |
| 无入口但生效 | min_normal_azimuth_span_deg | 代码用（rotation_model.cpp:617），但 load 不读 YAML → 固定 18° |
| 只写不读 | camera_origin_reference | runtime:1384 写、无读 |
| 半死 | LightBarRefineOptions 除 enabled 外全部字段 | 只能编译期改（lightbar_refine.hpp:32-44） |

### 4.5 默认值漂移与现场陷阱（P0）

1. **直接跑 build/training 不带环境变量** → 加载 configs/lesson04.yaml：aim_lead 25 ms（头文件默认）、confirm_frames 3、temp_lost 0.2、max_gap 0.25、无 motion_model 段（smooth_range=false）、无 rotation_model 段（用头文件默认，latch 250 ms）、fire_min_facing 0.0 → 静默变差（codemap R7）。
2. **Hybrid 默认权重路径失效**：run_realtime.sh 的默认 WEIGHTS=models/armor_pose.pt（不存在），回退到 ../week3/week3_submission/03_improved_pose/weights/best.pt（旧课程权重，仿真域 recall 2.51%）→ B 线实际退化为“纯几何 + 额外延迟”（《12-02 评估》§6.7 P0）。必须显式 --weights models/armor_pose_final_v3_best.pt 并核对 ready.json 的 weights_sha256。
3. **CPU ONNX 默认文件名也不存在**：脚本默认 models/armor_pose_640.onnx，而仓库只有 armor_pose_final_v3_640.onnx / mixed_v1_640.onnx → 需 RM_POSE_ONNX 显式指定。
4. **外参被误改**：t_camera2gimbal 置回 0 → 4.5 m 全项 0 命中（simulation.yaml:39-47 注释）。现场检查清单第一项。
5. **display=true + 无 X11**：namedWindow 抛 cv::Exception（main:231-234），进程退出且未发 STOP。

## 5. 创新点实现清单（答辩最重要）

### 5.0 先分清“课程骨架”与“项目新增”

| 项 | 课程初始提交（29af46e）给了什么 | 当前实现 |
|---|---|---|
| lessons/lesson03_detection.cpp | 13 行：接口注释 + TODO + return {} | 992 行完整检测 |
| lessons/lesson04_tracking.cpp | 28 行：TODO | 344 行（PnP 校验/CENTER） |
| lessons/lesson05_aiming.cpp | 22 行：TODO | 268 行（弹道/提前量/选板） |
| include/tracking_state.hpp | 空结构体 + “由学员设计跨帧状态” | 277 行 |
| include/types.hpp | Armor/Target/Command 字段、坐标系与接口约定 | 保留约定，扩展 motion/rotation/range |
| configs/simulation.yaml | 内参 + 25° 安装，t_camera2gimbal=[0,0,0] | 补枪口外参、火控容差、检测策略 |

结论：课程给的是**接口、坐标约定、相机内参与“识别一块装甲板”的任务边界**；检测、PnP 选解、跟踪、运动模型、旋转模型、弹道、火控、双模型接入、A/B 体系全部是项目新增（53 个提交，Round7→24→Sprint）。答辩时不要把 solvePnP 这类库函数说成创新，创新要落在“怎么选、怎么建、怎么验证”。

### 5.1 跨板伪配对抑制（比例门限 + 长度门控 + 大板拒绝）

- ①机制：bar_horizontal（灯条中心距/平均灯条长）判跨板伪装甲；阈值 3.0 只在平均灯条长度 ≥14 px 时生效；大板候选一律拒绝；比例不可信时退回大板判据兜底。
- ②代码：lesson03_detection.cpp:553、:567-574；types.hpp:34-46；simulation.yaml:11-18。
- ③问题：旋转靶两块 V 形板过渡角会被“左板右灯条+右板左灯条”配成跨板大板，PnP 解出伪位姿、跟踪锁死在两板之间。
- ④证据：跨板伪配对让 38.6% 跟踪帧锁在等效宽度 >0.18 m 的伪板心（round13 §1.1）；离线检测误检率 base 24.14%（det_lab §5.1）；比例+长度门控提交 c873164 记录 static 100%/100%。6 m 远靶必须豁免比例门限，否则空检 0.8%→29.5%、开火率 98.5%→43.8%（detection:559-566）。
- ⑤区别：开源多为“面积/长宽比+最近邻贪心”，对 V 形伪配对无专门判据；本项目把比例做成**长度可信时才生效**的条件判据，避免远距小灯条比例偏差反噬真板。

### 5.2 全局最优配对（最大权匹配 + 旋转专属 hint）

- ①机制：所有灯条两两配对，权值=置信度−0.45，在“灯条互斥”下求总权最大；n≤18 子集 DP 精确解，n>18 回退贪心；只在旋转帧启用。
- ②代码：lesson03_detection.cpp:304-312、:317-400、:294-300、:598；realtime_processor.cpp:137-143（hint 含 0.5 s latch）。
- ③问题：贪心按置信度排序会让高置信度候选互相“堵死”，留下低置信度伪配对；全局匹配从集合层面选最优。
- ④证据：离线旋转误检率 24.14%→1.38%、近静止 47.85%→0、平移 11.21%→0.68%（det_lab §5.1）；闭环旋转 best/mean 73.05/71.04→79.40/77.84、命中率 94.08%→99.68%、Δbest+6.34/Δmean+6.80、std 1.42→1.21（round24 §2.4）；远静止 hint=false 时逐项相同（Δbest −0.01~+0.03）。
- ⑤区别：主流开源多为“分数贪心+NMS”；本项目用精确最大权匹配，且用“只有旋转靶才开”的 hint 做到结构性无回归——算法正确性 + 组合安全双层设计。

### 5.3 四槽位多锚点关联

- ①机制：旋转有效时锚点=上一帧预测 + 模型四槽位预测（共 5 个），候选到最近锚点 ≤100 px 即关联；换板=换槽位，不再 lose/重捕。
- ②代码：runtime:836-851（锚点）、:856-883（最近锚点门控）、:806-809（默认开）。
- ③问题：单锚点关联在换板瞬间必失败 → lose → 图像中心重捕（2717 帧里 101 帧，3.7%），每次重捕要重新收敛速度并丢 2–3 帧控制。
- ④证据：rotation_used 71.2%→73.0%、控制占空 +0.7 pt（round24 §2.2）；8–15 m 远物伪板被“合法槽位锚点”挡掉（“observation beyond max target range”占旋转会话 2.6%）。
- ⑤区别：开源常做“预测单点关联+扩大 ROI”；本项目把整车模型四槽位直接当关联先验，换板变成“换槽位”而不是“换目标”。

### 5.4 整车旋转状态估计（转轴/半径/ω/相位、方位角域）

- ①机制：不再逐板跟踪，估计 C（转轴）、R、ω、φ 与四槽位高度；用**板心方位角**（sinφ=Δ·d0/R）而不是三维位置拟合；ω 网格搜索（步长 0.5）选相位残差最小；4 轮截尾 LS；距离/圆内/越界连续性三类物理预筛；偶发无效时 latch 450 ms；四槽位预测供选板/coast。
- ②代码：rotation_model.cpp:154-786、:239-257、:339-417、:419-497、:172-337、:617-630、:631-705；runtime:1227-1246；rotation_model.hpp:38-111。
- ③问题：逐板跟踪每 0.785 s 换板就要重建速度，而命中提前量 0.2–0.29 s 与换板同量级 → 旋转靶长期在“刚重新学习”的暂态；三维位置拟合又被 ±0.35 m 深度噪声淹没（半径仅 0.21 m）。
- ④证据：离线 window_valid 88.44%→93.96%（+5.5pp）、全观测 81.49%→85.93%，闭环 Δbest+4.03/Δmean+2.62 且 4/4 attempt 有效（rot_lab §2.1-2.2）；板法线相位不可用：等效 ω 只有 0.5–1.2 rad/s（真值 2.0，part2b §2）。
- ⑤区别：主流开源（sp_vision_25、awakening）用整车 EKF；本项目用“方位角域+网格搜索+截尾+物理门控”的批估计，用数据说明 EKF 边际收益不足，并点明“法线相位被安装先验压缩”是本仿真器特有陷阱（直接抄开源会失败）。

### 5.5 旋转提前量锚定与 image_age 双计修复

- ①机制：旋转状态锚定在最后一次观测的成像时刻 anchor_t；命中时长=(now−anchor)+lead+lead_bias+flight+25 ms，不再把已含 image_age 的 impact_lead 再加一次。
- ②代码：aiming:152-159（模式与 25 ms）、:168-192（from_anchor）；旧公式缺陷注在 :142-151。
- ③问题：旧式 from_anchor=(now−anchor)+impact_lead，而 impact_lead=image_age+lead+lead_bias+flight → image_age 计两次（p50 55 ms，相位多转 0.11 rad，板心切向偏 2.3 cm）。
- ④证据：4 arms 冲击级 A/B：切向偏差 −1.46→+0.25 cm，板心绝对误差 p50 2.14→1.58 cm，control +0.7 pt（round24 §2.1）；legacy 可回退。
- ⑤区别：开源通常只有“K·t+B”一阶补偿；本项目发现并修正“同一段时间被两个补偿项重复计入”的口径错误，并用弹着点切向偏差（σ 2.2 cm→SE 1.3 mm）而非面板 DPS 验证。

### 5.6 命中时刻最正对选板 + 迟滞

- ①机制：按命中时刻（0.22 s 名义+lookahead）预测四板位置/朝向，选 facing=n·(−u) 最大者；新板要比当前板更正对 0.10（约 6°）才换。
- ②代码：runtime:1247-1263、aiming:168-192、rotation_model.cpp:56-76。
- ③问题：两块板交替“最正对”时瞄点每帧跳约 0.3 m，云台永远不到位，开火率大跌。
- ④证据：迟滞 0.10 为 A/B 值：0.20 时 Δbest −1.98/−2.48（round24 §4），0.05/0.15 无稳定收益。说明：fire_min_facing=0.5 恒真（四槽位最正对恒 ≥0.707），真正限制是火控容差与云台到位（《12-02 评估》§6.5；codemap R8）。
- ⑤区别：开源选板常用“最近/最大框”；本项目用**命中时刻的物理朝向**选板，并承认朝向门控在本场景只是兜底。

### 5.7 各向异性测量噪声卡尔曼 + 横向野值门控

- ①机制：恒速 [p,v] KF；R=σ_depth²·u·uᵀ+σ_lat²·(I−u·uᵀ)，σ_depth=0.35 m、σ_lat=0.02 m；横向新息 >80 mm 只预测不更新；Joseph 协方差更新。
- ②代码：target_filter.cpp:45-97（:66-72 R、:78-83 野值、:90-96 Joseph）；runtime:1191-1217（旋转/换板帧只更新不输出）。
- ③问题：单目深度噪声被 80 ms 窗差分放大成 1–3 m/s 伪速度，0.24 s 提前量错 0.2–0.5 m——平移两次尝试差 30 个百分点的直接原因。
- ④证据：差分速度 p90 2.6 / p99 5.9 m/s（真值 ≤1）→ Round16 平移 66%→97%（97.25/97.27%）（round13 §6.6）；集成坑：旋转估计器必须吃原始观测、运动模型吃滤波后位置，否则旋转有效率 98%→33%、0 发（§6.6.1）。
- ⑤区别：开源多数用各向同性 R 或直接差分；本项目把相机误差的几何结构写进 R，并用“旋转帧只更新不输出”解换板平滑死锁。

### 5.8 关联失败保持 + 旋转模型 coast（2026-12-02 补丁，未提交）

- ①机制：锁定跟踪但关联失败时，若旋转模型 valid、物理包线合理（|ω|≥1.2、中心距 2.0–5.6 m、samples≥20）、运动类型兼容、距上次观测 ≤0.40 s，则不 lose，改走 miss() 用槽位 coast 维持控制/开火；新增 RM_ROT_COAST_MS。
- ②代码：runtime:79-90（coast 覆盖）、:884-909（保持分支）；补丁 20261202_rot_assoc_keep.patch；新二进制 a29f8919。
- ③问题：旋转靶斜视/换板时真板漏检+远处伪候选，“已锁定但关联失败”直接 lose 后从图像中心重捕伪板，伪板距离 >8 m 被量程门限拒 → 连续 2–5 帧无观测 → 控制/开火中断。
- ④证据：控制占空 92.1%→98.3%、中断 66 段/4.30 s→19 段/1.06 s、命中率 99.1%→99.9%、rotation Δbest+3.48/Δmean+4.97（两轮同向）；Hybrid 同样 +1.55/+2.02；keep200 反而退化，只采纳 120 ms（《12-02 DPS 方案》§4.3、§4.8）。
- ⑤区别：一般做法“关联失败就重捕”；本项目用模型可信度做分支决策，并要求保持不降低命中率——实测命中率升到 99.9%，说明没有“盲射”。

### 5.9 网格 LM 精修（10 次迭代与历史负结果处理）

- ①机制：PnP 种子→3D 灯条网格投影→复现 minAreaRect 端点→8 维角点残差+2 维安装先验→LM 数值雅可比→取最优候选；迭代数做成 YAML/env 旋钮。
- ②代码：runtime:152-263、:1064-1108、:210-218。
- ③问题：minAreaRect 的 AABB 端点与真实 3D 网格端点有系统差，直接进 PnP 会把板宽/深度估偏。
- ④证据：12-01 迭代 20→10 四项不降、旋转 mean 76.87→79.35/best 77.55→82.44、处理 p50 17→10–11 ms（sprint §2）；但 11-27 同改动在旧组合下旋转 −5.9（《12-02 评估》§6.8 第 4 条）——结论依赖代码组合。
- ⑤区别：开源多直接信 PnP 或做角点插值；本项目用“真实灯条网格+安装先验”的物理模型做 LM，迭代数交给闭环 A/B 而非离线残差。

### 5.10 ROI 低阈值兜底（距离门控 + 旋转槽位 ROI）

- ①机制：严格检测整帧空+已锁定+距离 ≤5 m+距上次成功 >35 ms 时，以已锁板外扩框低阈值（40）重检；旋转 Lost/空检且 latch 合理时，用“模型预测最正对槽位”的像素位置裁 2×板宽小 ROI 重检。
- ②代码：realtime_processor.cpp:152-181、:182-245；lesson03_detection.cpp:946-967。
- ③问题：旋转靶 ~45° 相位外圈灯条过不了严格阈值，整帧丢检 35%；但全局低阈值会把场地虚线配成 0.5 m 外伪装甲（平移最好值 86.8%→66.2%）。
- ④证据：ROI 兜底把闭环空检率 21%→0.15%（round13 §2.2）；≤5 m 门控因 6 m 低阈值角点把俯仰抖到 ±0.02 rad、can_fire 98.5%→43.8%；“当帧就兜底”使射击 147→134、DPS 41.2→40.7，退回 35 ms 门限。
- ⑤区别：开源常用“整帧降阈值/扩大 ROI”；本项目把兜底限制在预测附近且只在“快丢跟踪”时，量化了全局低阈值的反作用——宁可不检、不可乱检。

### 5.11 弹道/距离/竖直偏置

- ①机制：重力+迭代飞行时间（≤30 次、收敛 1 ms）；弹速每帧取反馈；距离 EMA（α=0.22）只作用于弹道距离项、方向仍用预测；高度 EMA（α=0.25）；竖直偏置 32 mm；阻力 RK4 保留但默认关。
- ②代码：aiming:10-26、:28-106、:162-264；runtime:1133-1143。
- ③问题：PnP 距离噪声 ±0.35 m → 俯仰指令抖 ±0.025 rad，远超 0.007 容差，can_fire 只有 46%；静态弹着点系统性偏高 41 mm（相对 CENTER 32 mm）。
- ④证据：距离 EMA+竖直偏置后静态三项贴上限（round13 §1.3/§1.4）；阻力开启“打低”故默认关（《12-02 评估》§6.6）。
- ⑤区别：开源常把预测位置直接进弹道；本项目把方向与距离拆开——方向用模型、距离用长时 EMA，解决“俯仰抖动→门控误杀”。

### 5.12 指令算完即发 + completion-wake/republish 发布链路

- ①机制：处理线程算完立即 notify，主线程 wait_latest 唤醒后立刻发布；同时每输入帧 republish 最新命令，50 ms 无新结果 keepalive（hold 控制、shoot=false）。
- ②代码：realtime_processor.cpp:301-309；main.cpp:343-407；io:408-442。
- ③问题：旧结构“先 read 等下一帧再取 latest”额外引入 7–11 ms；republish 保持消息密度以匹配仿真器“每帧只消费一条最新指令”。
- ④证据：历史全链路 ≈70.6 ms（采集→read 34.3+read→解算 27.2+解算→发布 9.1 p50/19.6 p90）；mesh10+completion-wake/republish 合计把 result_age p99 降 18–95 ms；但 200/120/100 Hz 定时保发 A/B 否决（−0.4~−3 DPS）。
- ⑤区别：开源常见“同步 read→process→write”；本项目把“算完即发”与“输入帧保发”分离，并用 A/B 证明过度提高发布率反而变差。

### 5.13 NN 全帧兜底（结构性门控）

- ①机制：只在“几何整帧空+已有跟踪+旋转模型连续有效+phase≠Lost”时同步调网络；full 模式只接受落在“模型预测槽位像素门（2.5 板宽，40–120 px）”内的检测；ROI 模式只对最正对的前 2 槽位裁图。
- ②代码：realtime_processor.cpp:246-325；nn_proposal.cpp:17-140。
- ③问题：早期对任意丢检帧跑网络，静止/平移靶多检侧板/背景，喂给旋转估计器后伪造圆周运动（hybrid 远静止 generation 95 次、命中率 38%）。
- ④证据：Round24 配对 A/B rotation Δbest+3.47/Δmean+1.12（一轮正一轮负）；12-02 live 触发率约 1/3 帧，同步推理把 p95/p99 抬到 20/28 ms、fps 57.9，旋转 DPS 反低 5 分（《12-02 评估》§4.5、§7.2）。
- ⑤区别：开源 NN 通常作主检测；本项目把 NN 定位为“只在几何失效且模型可信时启用的第二观测源”，非旋转场景零行为变化——检测能力与系统安全解耦。

### 5.14 双模型同后端异构前端 + 异步分类

- ①机制：两线共享 PnP/跟踪/滤波/预测/旋转/弹道/火控/发布，只换检测前端；NN 分类离开控制路径（TTL 缓存回填）。
- ②代码：hybrid_classifier.cpp:348-471、:409-430、:442-470；detection:983-991（RM_DETECTOR）。
- ③问题：双线各自维护后端会让每次改动双份验证；NN 同步调用会阻塞控制线程。
- ④证据：异步化后 hybrid 远静止 +2.44、平移 +1.78、旋转 +2.71 mean DPS，p99 尾延迟 −57~−94 ms（《12-02 评估》§4.7）；两线同配置使 A/B 成为控制变量实验（§2.2）。
- ⑤区别：开源通常“一个视觉管线+可选 DNN”；本项目把“模型”定义成“冻结代码+参数”，同一二进制切换前端，让双模型对比可复现。

### 5.15 可复现 A/B 协议与证据链

- ①机制：同二进制、同会话交替（A,B,B,A）、多 round 配对；非回归 guard band（mean −1.5、best −1.0 DPS）输出 VERDICT=PASS/REGRESS；保存二进制/YAML/仿真器 SHA、协议参数与 run_summary；负结果保留并写回滚开关。
- ②代码/文档：experiments/ab_eval.py、bench.py、docs/ab_protocol.md（§3.2-4.3）、models/SHA256SUMS；环境变量回退开关见 §4.3。
- ③问题：单发方差极大（far 极差 16.9 DPS、translation 5.5–9.9、rotation 6.5），跨会话比较会把噪声当收益；历史上多次“离线涨、闭环跌”。
- ④证据：AB 协议记录 far 在 n=4 时 1.5 DPS 门限比噪声 SE 还小，零差异也有约 20–25% 概率误判 REGRESS（ab_protocol §3.2），故用 3 round+配对差；round24/det_lab/rot_lab 每个结论都带原始目录与 SHA。
- ⑤区别：这是“科研级”而非“调参级”验证体系。

---

## 6. 负结果与失败模式

### 6.1 已否决尝试（trial → 结果 → 决策）

| # | 尝试 | 结果 | 决策/证据 |
|---|---|---|---|
| 1 | 灯条端点 50% 剖面亚像素 | 合成误差降 3–6 倍；仿真闭环旋转 −6 pt、平移 −13~16 pt、打车身翻倍 | 默认关（lightbar_subpixel §6.1） |
| 2 | 粘连灯条再分割 v2 | 离线 rotation 不变、static_far −0.94pt；闭环三开关 −6.5 DPS | 默认关（det_lab §5.1、round24 §4） |
| 3 | 局部自适应阈值（慢版） | 覆盖 52.9→82.5%，但单帧 1.8→13.4 ms（p90 34.5）→ 闭环 −6.5 | 默认关（det_lab §5.2） |
| 4 | B-fast v2 低延迟局部阈值 | 离线覆盖 52.9→80.9%、触发帧 +0.1 ms；闭环 Δmean −2.61（R1 −5.71/R2 +0.48） | 默认关（det_lab §5.3） |
| 5 | PnP 联合支解（IPPE∪迭代+多帧投票） | 离线错支 19–22%→2–3%、yaw p90 61–140°→1.6–5.6°；闭环旋转 42.8→40.3 | 默认关（《12-02 评估》§6.3） |
| 6 | 发布率 200/120/100 Hz 定时保发 | Δbest −2.5~−3 / −0.4~−0.9（订阅端积压陈旧指令） | 默认关（round24 §4） |
| 7 | 240 Hz 独立发布线程 | 发射数 184/183 不变；旋转 −4.17（双写线程旧快照回退） | 放弃（《12-02 DPS 方案》§4.6） |
| 8 | 延长旋转 coast 200/300 ms | Δmean −1.38/−1.64；keep200 也不如 keep120 | 保持 120 ms（§4.2/§4.3） |
| 9 | 开火朝向门控 0.85 | Δbest −22.34（过早限射速） | 保持 0.5（且恒真） |
| 10 | 选板迟滞 0.20/0.05/0.15 | −1.98/−2.48；+0.08；−0.40 | 保持 0.10（round24 §4） |
| 11 | 旋转 EKF/recency/ω 细网格/MAD/per-slot | 离线无正向或闭环风险；MAD 曾离线 39.7→86.3% 但闭环命中 60%→47/37% | 全部默认关（rot_lab §2） |
| 12 | 空气阻力弹道 | 仿真无阻力，开启打低 | 默认关（《12-02 评估》§6.6） |
| 13 | 平移 coast 80/accel_psd 6/sine 3200 | 方差极大、无稳定收益 | 未采纳（round24 §4） |
| 14 | 整帧低阈值兜底 | 平移 0.5 m 伪甲，最好值 86.8→66.2 | 改 ROI+距离门控（round13 §2.2） |
| 15 | 优先配对“最近灯条” | 3 m 静止正面板被拆散，开火率 20% | 关闭（types.hpp:41-45） |
| 16 | “0.18–0.45 m 跳变=换板” | 静止侧板被当换板，瞄点 ±5° | 回退（round13 checklist） |
| 17 | 运动模型速度接 velocity_valid | 换板抢射、旋转命中率下降 | 只用于命中预测（part2b §4） |
| 18 | NN 兜底放开到任意丢检帧 | 伪造圆周运动、hybrid 远静止 generation 95、命中 38% | 结构性门控（round24 §0.3） |
| 19 | Hybrid 作为主检测线 | 旋转 −5 DPS、p99 28 ms、fps 57.9 | 只做兜底/演示（《12-02 评估》§7.2） |
| 20 | Part2A 版大板拒绝（SIZE_POLICY=small） | DPS 21.36 vs 22.98（4 attempts） | 默认关；后由比例+长度门控替代（part2a §4.2） |

### 6.2 被否决后又在“新代码组合”下采纳的（答辩要能解释，不是自相矛盾）

| 项 | 旧结论 | 新结论 | 差别 |
|---|---|---|---|
| mesh 10 次迭代 | 11-27 旋转 −5.9 | 12-01 四项不降、旋转 mean +2.5 | 全局配对默认开启后输入变干净，mesh 短板被压住 |
| 大板/比例门限 | part2a 大板拒绝负（21.36 vs 22.98） | c873164 比例+长度门控，static 100% | 旧版无“长度≥14 px 才判比例”的豁免，远靶被误杀 |
| 四槽位关联 | part2b“关联四槽位+换板不清状态”负 | round24 多锚点关联 rotation_used +1.8 pt | 新版用槽位匹配决定是否重捕/用切向速度，不是无条件保留旧状态 |
| 旋转模型速度 | part2b“模型速度接 velocity_valid”负 | 12-01 切向速度在重捕首帧恢复 velocity_valid，正收益 | 旧的是运动模型速度，新的是整车圆周切向速度 |
| 25 ms 提前量 | part2a aim_lead=25 过补偿 | 旋转专属 +25 ms 正收益 | 前者全局 aim_lead，后者只作用于旋转且修掉 image_age 双计 |

### 6.3 当前真实弱点（主动说，反而加分）

| # | 弱点 | 证据/影响 |
|---|---|---|
| 1 | 旋转检测覆盖 77%，>55° 粘连 200–300 ms 无检测；未中集中在 Environment（±90° 换板/相位分支错误，128–236 mm）与 Body（7–8 cm） | 《12-02 评估》§3.2；rot_lab §1.4 |
| 2 | 旋转剩余空间约 2 DPS（89.4 vs 上限 91.5），再提升要动检测/关联，风险高 | 《12-02 DPS 方案》§5 |
| 3 | mesh 默认“所有候选×10 iter”是 p50 主开销；selected_only 可减半但未默认 | runtime:1078-1087 |
| 4 | 滤波器速度输出被短窗 LS 覆盖 → accel_psd 等速度参数调参无效 | runtime:1307-1333；codemap R5 |
| 5 | fire_min_facing 恒真；prediction_horizon 仅预览；mounting 权重硬编码；min_normal_azimuth_span 无 YAML 入口 | §4.4 |
| 6 | 检测层两个无锁全局 hint，预览线程与处理线程存在数据竞争（UB） | detection:114-116；codemap R2 |
| 7 | 配置默认陷阱：直接跑二进制用 lesson04.yaml；hybrid 默认权重回退旧课程权重；CPU ONNX 默认文件名不存在；display=true 需 X11 | §4.5；《12-02 评估》§6.7 |
| 8 | final_v3 未完成训练（6/8、val=false、fraction 截断 35% 全帧）；真实域 0.725 < mixed_v1 0.780 | 《12-02 评估》§4.2-4.3 |
| 9 | 旋转半径单一 nominal 0.21（真实 0.2024–0.2183，8 mm 未建模）；per-slot 修正默认关 | rotation_model.hpp:44、:95 |
| 10 | 能力包线 3–6 m：7/8 m 静止靶 0 发 | 《12-02 DPS 方案》§4.5 |
| 11 | 无长时间压测/ASAN；hybrid worker 最坏阻塞 2 s/ROI | 《12-02 评估》§6.7；pose_inference.cpp:32-34 |
| 12 | 静止/平移没有全局配对（hint 只在旋转开），仍靠比例门限+贪心 | realtime_processor.cpp:137-143 |

---

## 7. 答辩深挖点 15 条

**Q1：为什么 PnP 用 IPPE 双候选，而不是迭代法？**
平面 4 点求解有解析解，IPPE 给出两个镜像候选，不需要初值、耗时可预测（几十 µs），适合 60 fps 硬实时。迭代法本质是同一代价函数的局部优化，要初值、迭代次数不定；离线蒙特卡洛显示两者距离精度等价，真正的差别是斜视板的 yaw 二义性。所以我们不是“只用 IPPE”，而是“IPPE 双解 + 重投影 3 px + 安装法线先验 + 上一位姿连续性”做选解，并额外实现了“IPPE ∪ 迭代 + 多帧投票”的联合支解（默认关，因为闭环旋转 42.8→40.3 反而退化）。答辩要点：**解算不是瓶颈，选解才是**；错支是选解问题不是求解问题。

**Q2：为什么旋转靶要“整车建模”，而不是继续逐板跟踪？**
逐板跟踪在换板瞬间（4 板 90°、2 rad/s，每 0.785 s 一次）必须重建速度，而命中提前量约 0.29 s，与换板同量级——于是旋转靶长期处在“刚重新学习”的暂态，速度永远收敛不到位。整车建模把状态换成“转轴 C、半径 R、ω、相位 φ、四槽位高度”，换板只是相位跨 π/2 分支，速度/相位连续。另一个关键：三维位置拟合会被 ±0.35 m 的单目深度噪声淹没（半径只有 0.21 m），所以改用**板心方位角**做拟合。证据：离线估计器有效率 88.4%→94.0%，闭环旋转 +4 DPS；板法线相位不可用（等效 ω 只有 0.5–1.2 rad/s，真值 2.0）。

**Q3：四槽位关联怎么处理换板？**
旋转模型有效时，关联锚点不只是“上一帧那块板的预测”，而是“上一帧预测 + 模型预测的四个槽位”共 5 个锚点，候选到最近锚点 ≤100 px 即关联（runtime:836-883）。换板时新板正好落在另一个槽位预测附近，于是“换板=换槽位”，不再触发 lose 与图像中心重捕。进一步用槽位匹配决定两件事：换板帧用模型切向速度（而不是不可信的短窗差分）恢复 velocity_valid；深度跳变 >0.5 m 但横向与槽位一致时不判重捕。证据：rotation_used 71.2%→73.0%，控制占空 +0.7 pt；重捕首帧少丢 1–2 帧控制。

**Q4：image_age 为什么会计两次？怎么发现的？**
旋转模型把状态锚定在最后一次观测的成像时刻 anchor_t，旧代码命中时刻 = (now−anchor) + impact_lead，而 impact_lead 里已经含 image_age = now−timestamp，于是图像年龄被算了两遍。按 p50 55 ms 算，相位多转 0.11 rad（2 rad/s），板心切向偏 2.3 cm。发现方式是“冲击级指标”：从 hits.jsonl 逐发分解弹着点相对板心的径向/切向偏差（σ 2.2 cm，SE 1.3 mm），比面板 DPS 灵敏一个量级。修复后 from_anchor = (now−anchor) + lead + lead_bias + flight + 25 ms，切向偏差从 −1.46 cm 变为 +0.25 cm，绝对误差 p50 2.14→1.58 cm，并保留 RM_ROT_ANCHOR_MODE=legacy 回退。

**Q5：全局配对复杂度多少？为什么不用匈牙利算法？**
候选对是“灯条两两配对”，每帧灯条数很少（旋转场景典型个位数），所以用 O(2^n·E) 的子集 DP 在 n≤18 时精确求解最大权匹配（最坏约 26 万状态，实际远小），n>18 回退贪心（lesson03_detection.cpp:317-400）。真正重要的不是算法选择，而是**只在旋转帧启用**（运行时 hint）——全局配对会丢一些“真但弱”的配对，对远静止有 −1.05~−4.47 的副作用，hint 把它变成结构性无回归。证据：离线旋转误检率 24.14%→1.38%，闭环 Δbest+6.34/Δmean+6.80。

**Q6：NN 兜底为什么只开旋转？**
早期版本对“任意丢检帧”都跑全帧网络，网络在静止/平移靶上会额外检出侧板/背景；这些观测喂给旋转估计器后拟合出“圆周运动”，产生假 rotation_used 与反复重捕（hybrid 远静止 generation 95 次、命中率 38%）。现在门控是四条件：几何整帧空 + 已有跟踪 + 旋转模型连续有效（streak≥5）+ pose 后端可用，并且 full 模式只接受落在“模型预测槽位像素门”（2.5 板宽，40–120 px）内的检测。这样网络观测不可能再喂出伪旋转，非旋转场景零行为变化。代价是旋转帧触发率高（约 1/3 帧），同步推理把 p99 抬到 28 ms、DPS 反而低 5——所以它只是“第二观测源”，不是主检测。

**Q7：如何保证不把噪声当速度？**
三层：①测量噪声各向异性卡尔曼（横向 20 mm、深度 350 mm），按视线方向构造 R，让滤波器“只信横向、不信深度”（target_filter.cpp:66-72）；②横向新息 >80 mm 视为坏观测，只预测不更新（:78-83）；③短窗速度要至少 3 样本、时间跨度 ≥30 ms 才算有效（runtime:1307-1333），否则清零并让 velocity_valid=false。旋转靶另有第四层：换板/旋转帧滤波器只更新不输出，速度改用整车模型的圆周切向速度。证据：差分速度 p90 2.6 m/s、p99 5.9 m/s（真值 ≤1）→ 平移命中率 66%→97%。诚实短板：滤波器速度输出随后被短窗最小二乘覆盖，所以 accel_psd 这类“速度参数”实际调不动速度，只能影响位置。

**Q8：fire_min_facing=0.5 数学上恒真，为什么还留着？**
四槽位互差 90°，“最正对”的那块板 facing=n·(−u) 恒 ≥cos45°≈0.707，迟滞 0.10 最多放宽到 0.607，仍 >0.5，所以这个门控在本场景从不生效。它保留的意义是“兜底语义”——如果槽位不是严格 90°（真实车体 87.8–92.2°）、或未来改成非四槽位模型，门控才会起作用。真正限制开火的是火控容差（yaw 0.016 rad、pitch 0.007 rad）与云台到位判据。答辩时应主动承认“这是兜底不是主策略”，并给出数学证明，比硬说“我们做了朝向门控”更可信。

**Q9：运动模型怎么在线选？为什么不是固定正弦？**
候选四种：匀速/二次/正弦/整车旋转（Turret 默认关）。选择规则不是“场景分类”，而是**匹配提前量的在线验证**：每 2 帧用 h=200 ms 之前的数据拟合，预测当前观测，比较横向+竖直误差并做 EMA（α=0.35）；采用条件是误差 ≤80 mm 且 <0.8×匀速误差，带 20% 相对滞回；最后还有“0.2 s 预测偏离当前 >1 m 就回退匀速”的护栏。为什么不固定正弦：正弦只对平移靶有效，旋转靶所有模型误差都是 15–23 cm（换板锯齿），必须回退匀速并由整车模型接管；固定模型还会在“模型不适用”的场景主动变差。证据：平移正弦验证误差 ~1 cm vs 匀速 4.5 cm；放宽模型保持阈值反而使平移 69.0%→66.2%（已回退）。

**Q10：为什么用方位角而不是三维位置拟合转轴？**
三维位置拟合等价于“用观测点拟合空间圆”，但单目 PnP 的深度噪声在 4.5 m 小板上约 ±0.35 m，而圆半径只有 0.21 m——信噪比小于 1，必失败。方位角由像素位置决定，误差约 0.2°，板心横向偏移 R·sinφ 在 4.5 m 处对应 ±2.7°，信噪比足够。所以用 sin(φ)=Δ·d0/R 把横向角映射成相位，再对 φ 做展开、ω 网格搜索与截尾最小二乘。转轴位置则用“板心 − R·方向偏移”的逐分量中位数（对坏 PnP/伪观测稳健，均值会被一个 10 cm 的 z 跳变拖走）。这也是为什么不用 EKF：观测函数在方位角域是强非线性的，批估计 + 物理门控更直接，且实测 |ω| 误差 <0.06 rad/s、转轴 <2 cm，EKF 没有数据支持的增益。

**Q11：弹道为什么默认不用空气阻力？25 m/s 下提前量多少？**
仿真器 [projectile.aerodynamics] enabled=false，弹丸只受重力（config.toml），开阻力模型反而“打低”，属负结果，所以默认关、保留 RM_BALLISTIC_DRAG 开关。弹道用重力 + 迭代飞行时间（≤30 次、收敛 1 ms），弹速每帧取反馈（仿真 25 m/s）。4.5 m 平射飞行约 0.19 s；命中提前量 = image_age（p50 35–40 ms）+ aim_lead 5 ms + lead_bias 45 ms + flight ≈ 0.29 s，2 rad/s 下约 33°——这就是旋转靶必须用整车模型的原因（单板速度外推在 33° 相位上误差太大）。竖直偏置 32 mm 是静态弹着点偏高 41 mm 的标定修正，静止靶速度为 0 不受提前量影响。

**Q12：completion-wake + republish 为什么既降延迟又不重复开火？**
旧结构是“read 等到下一帧 → 再取 latest”，额外引入 7–11 ms；completion-wake 让主线程阻塞等“结果完成”的通知，结果一就绪立刻发布。republish 则是每个输入帧重发最新命令——这是为了匹配仿真器“每帧只消费一条最新指令”的行为，保持消息密度；它复刻的是 legacy 基线本就有的行为，不是新增的重复开火。安全上：结果超过 150 ms 视为过期不发布；50 ms 无新结果走 keepalive（重发控制量但 shoot=false）；can_fire 还要求云台到位。200/120/100 Hz 定时保发被 A/B 否决（−0.4~−3 DPS），说明“发得更多”不等于“打得更多”。

**Q13：mesh 10 次迭代为什么现在正收益？11-27 不是 −5.9 吗？**
11-27 的负结果发生在一个更“脏”的检测/关联组合下：跨板伪配对率高、关联易跳，mesh 精修的近似端点模型在这种帧上会把位姿拉偏。12-01 之前全局最优配对（旋转专属）与关联修复已经把输入喂干净，同样的 10 次迭代不再被坏观测放大，反而因为处理 p50 从 17 ms 降到 10–11 ms 缩短了整条链路，四项不降、旋转提升（mean 76.87→79.35）。这不是“历史结论错了”，而是“代码组合变了，结论必须重新做同二进制 A/B”。答辩要讲清“同二进制配对”原则：任何历史数字脱离当时的二进制/YAML/仿真器版本都不可比。

**Q14：为什么 6 m 远靶不能用 ROI 低阈值兜底？5 m 门控怎么来的？**
6 m 灯条只有 1 px 宽，低阈值检出的角点质量差：z 方向抖动被放大到 ±0.02 rad，而 pitch 到位容差只有 0.007 rad，can_fire 从 98.5% 掉到 43.8%，稳定性反而变差；远靶的漏检本来就是“灯条闪烁”性质，用 coast（静止 100 ms）+ 检测层连续 12 帧低阈值兜底更可靠。所以 ROI 兜底限定在 ≤5 m，且要“整帧空 + 已锁定 + 距上次成功 >35 ms”才触发；当帧就兜底曾让射击数 147→134、DPS 41.2→40.7，已退回 35 ms 门限。这是“检测能力不能以牺牲位姿质量/开火率为代价”的典型取舍。

**Q15：为什么 B 的网络 recall 99% 却 DPS 更低？如果重来怎么选？**
因为考核比的是完整系统：B 把旋转检测覆盖从 77% 提到 96.5%，但 observed 只从 93.8% 变 92.9%、control 从 91.4% 变 90.3%——瓶颈在控制占空/关联/延迟，不在“能不能检出”。NN 兜底是同步调用，每次 6–8 ms，旋转帧约 1/3 触发，把 p95/p99 从 13/16 ms 抬到 20/28 ms、帧率 57.9，最终旋转 DPS 80.47 vs A 85.43。如果重来：仍会做双模型（它是很好的“检测上限”实验与自由演示素材），但正式计分选 A（零外部依赖、三次独立会话 87.63/88.07/88.61 可复现），B 只做备份/演示；并且更早把“NN 异步化 + 结构性门控”做完，避免同步阻塞。

---

## 附录 A：数据冲突与“不要引用”的历史结论

| # | 冲突/历史项 | 事实与处理 |
|---|---|---|
| 1 | HEAD 54560eb vs 当前二进制 a29f8919 | 工作区有未提交补丁（旋转关联保持）；评估报告的 85.43/80.47 来自补丁前二进制 b1190de2。引用数字时必须注明“补丁前/后” |
| 2 | 旋转项 A 85.43 vs 89.41 | 前者是 12-02 18:41 冻结二进制实测（2 attempts），后者是 12-02 晚补丁后 4 attempts 配对 A/B 的 best；不是同一版本，不可直接混表 |
| 3 | 全局配对增益 +8.01/+9.58（det_lab §0/§6）vs +6.34/+6.80（round24 §2.4） | det_lab 引用的是更早一批 A/B；round24 给出归档矩阵（73.05/71.04→79.40/77.84），内部自洽（79.40−73.05=6.35）。**采用 round24** |
| 4 | 跨板伪配对比例 38.6% / 24.14% / 1.38% | 三个不同口径：38.6%=跟踪帧锁伪板心（round13 §1.1）；24.14%=离线检测误检率（det_lab base）；1.38%=全局配对后误检率（det_lab pair）。不可混用 |
| 5 | mesh10：11-27 −5.9 vs 12-01 + | 代码组合不同；历史结论不代表当前实现（《12-02 评估》§6.8 第 4 条） |
| 6 | hybrid depth_sigma=600 | **历史/已否决**：该参数在 8394485–2d6602d 区间根本没被读取，当时“600 提升平移”只能是会话噪声；接线后 A/B（远静止 87.45 vs 88.65、平移 82.20 vs 82.73）否定 600，已采纳 350（docs/hybrid_tracking_config.md §2-3） |
| 7 | hybrid 专用 yaml 的“历史成绩” | **不可引用**：归档 19 条 hybrid run_summary 全部使用主 yaml，0 条使用 hybrid yaml；coast_static 250 从未用于正式矩阵。若答辩说“B 用独立配置”会被追问（《12-02 评估》§6.8 第 1 条） |
| 8 | “final_v3 训练场景全帧 4190” | **文档口径错误**：实际 fraction 截断后只训练 6785 张，其中 rotation 全帧仅 536 张，static/translation 全帧 3126 张未入训练（《12-02 评估》§4.2） |
| 9 | 11-27 之前的旋转分数 | **不可与修复后混表**：含仿真器 QueryFailure 漏计（保真修复 5741cf3f 之前），旋转绝对 DPS 整体偏低（对所有考生一致） |
| 10 | 11-24 dual_line 的 44.74 / 21.85 / 18.38 | **历史/已过时**：当时仿真器二进制、外参（t=0）、检测链路都不同；用 16 次计分复核只能说明当时状态，不能与当前比较 |
| 11 | part2a 的“4.5 m 静止 0 命中” | 已修复：根因是 t_camera2gimbal=[0,0,0] 把相机光心当枪口，修正后 133/133（part2a §2.3）。不要当成现网缺陷 |
| 12 | codemap 的 R1（from_anchor 双计） | **已过期**：当前代码已修复（aiming:152-175）。codemap 的 R5（滤波速度覆盖）、R6（coast 沿用 stable_frames）、R8（fire_min_facing 恒真）**仍然成立**；R9 中 max_normal_azimuth_span_deg 实际已被代码使用（rotation_model.cpp:617），只是没有 YAML 入口 |

## 附录 B：关键证据索引

| 主题 | 文件 |
|---|---|
| 双模型总评、四项实测、25 问答辩 | 20261202_双模型考核评估报告.md（§3.6、§4.8、§6、§10.4、附录 A） |
| 旋转补丁与 DPS 上限、负结果 | 20261202_DPS提升与优化方案.md（§1.1、§4.2-4.10、§7） |
| 代码地图（时序/函数/线程/延迟/死配置） | docs/codemap_pipeline.md（§1.1、§3.5、§5.3、§6） |
| Round24 全局配对/多槽位/锚定/NN 重训 | docs/round24_upgrade_report.md |
| 旋转损失归因与估计器 A/B | docs/rot_lab_report.md（§1、§2.1） |
| 检测 GT/覆盖率/全局配对离线 | docs/det_lab_report.md（§5、§6） |
| NN 重训/契约/指标 | docs/nn_lab_report.md（§1、§6） |
| 亚像素负结果 | docs/lightbar_subpixel.md（§6.1） |
| 早期外参/火控/两遍选板修复 | docs/part2a_optimization_report.md（§2、§3） |
| 运动模型/coast/负结果 | docs/part2b_optimization_report.md |
| A/B 协议与 guard band | docs/ab_protocol.md（§3.2-4.3） |
| 权重/契约/复现 | models/README.md、models/*.json、models/SHA256SUMS |
| 仿真器计分物理 | simulation/simulator/config.toml、src/ros2/plugin.rs:564（10 Hz）、src/ballistics.rs（swept/QueryFailure） |

## 附录 C：一句话答辩口径

> “我们做的不是两个检测器，而是**一条可复现的自瞄系统 + 两套可替换的检测前端**：后端用 IPPE 双解选解、各向异性卡尔曼、运动模型库、整车旋转状态估计、弹道与火控门控把观测变成命中；前端 A 是纯几何，前端 B 在几何失效且旋转模型可信时用 YOLO26n-pose 兜底。所有改动按同二进制配对 A/B 验证，负结果全部保留开关；当前本地官方口径 A 线加权 87.6–88.6（补丁后约 89–90），主要瓶颈是旋转控制占空而不是模型精度——这也是我们敢在答辩里展示负结果和失败模式的原因。”
