# 控制管线地图（codemap_pipeline）

> 本文件是**只读代码测绘**产物：除本文件外未修改仓库任何内容，未编译/运行/bench，未做 git 写操作。
>
> - 仓库：`/home/minsu/RM/hnurmvision_edu`
> - 源码基线：`git HEAD = 27b571ab4954cf6e01c9417e6f9e0f09e7d28ce9`（2026-11-27）；测绘时源码目录 `src/ include/ lessons/ io/ configs/` 与 HEAD 一致（未提交改动仅 README/docs/simulation，不影响行号）。
> - 测绘日期：2026-11-30。
> - 行号格式：`文件:行号`。没有特殊说明时，行号指向该函数/语句起始行。
> - 覆盖的必读文件：`src/main.cpp`、`src/realtime_processor.cpp`、`include/realtime_processor.hpp`、`src/lesson04_runtime.cpp`（1261 行分段读）、`include/tracking_state.hpp`、`src/target_filter.cpp`、`src/motion_predictor.cpp`、`include/motion_predictor.hpp`、`src/rotation_model.cpp`、`include/rotation_model.hpp`、`lessons/lesson03_detection.cpp`、`lessons/lesson04_tracking.cpp`、`lessons/lesson05_aiming.cpp`、`include/fire_control.hpp`、`include/ballistics.hpp`、`src/lightbar_refine.cpp`、`io/config.cpp`、`io/config.hpp`、`configs/lesson05_tracking.yaml`、`configs/simulation.yaml`。
> - 额外为把"ROS 收图/发令、时间同步、发布门控"补全，读了 `lessons/lesson02_io.cpp`、`include/lessons.hpp`、`include/types.hpp`、`include/io_context.hpp`、`include/pose_history.hpp`、`include/pose_inference.hpp`、`include/hybrid_classifier.hpp`、`src/hybrid_classifier.cpp`（关键片段）、`include/lightbar_refine.hpp`、`include/target_filter.hpp`、`CMakeLists.txt`、`scripts/run_realtime.sh`、`experiments/bench.py`（关键片段）以及少量 docs 审计记录（只在标注处作为证据引用）。

## 0. 坐标、单位与数据结构速查

### 0.1 坐标/单位约定

| 项 | 约定 | 证据 |
|---|---|---|
| 相机系 | 光学系，x 右 / y 下 / z 前 | `include/types.hpp:18-20` |
| 云台/IMU 参考系（reference） | IMU 稳定系：x 前、y 左、z 上；`Target.position/velocity` 均在此系、相对**枪口**原点 | `include/types.hpp:64-68`；`include/lessons.hpp:21-30` |
| 相机→参考系旋转 | `R = imu.normalized().toRotationMatrix() * c.camera_to_gimbal` | `src/lesson04_runtime.cpp:744` |
| 参考系原点平移 | `offset = imu.normalized() * c.camera_to_gimbal_translation` | `src/lesson04_runtime.cpp:745` |
| 板心位置 | `next.position = R * t_center_camera + offset` | `src/lesson04_runtime.cpp:1000` |
| 角度/距离 | `Command` 用 rad（yaw/pitch 绝对角）与 m；IO 层转 degree | `include/types.hpp:96-108`；`lessons/lesson02_io.cpp:418-431` |
| 时间 | 单调时钟 `steady_clock`；图像时间戳是"曝光时刻映射到 steady" | `include/types.hpp:12-14`；`lessons/lesson02_io.cpp:80-96` |
| 俯仰零点 | 枪口固定 25° 安装，`pitch = 25° - ballistic.theta` | `lessons/lesson05_aiming.cpp:237`；`configs/simulation.yaml:34-38` |

### 0.2 主数据类型（按数据流顺序）

| 类型 | 定义 | 关键内容 | 生产者→消费者 |
|---|---|---|---|
| `SensorData` | `include/types.hpp:26-32` | `image`(BGR 独立内存)、`timestamp`、`imu_q`、`bullet_speed`、`ros_stamp_ns` | `IoContext::read` → main → `RealtimeProcessor::submit` |
| `Armor` | `include/types.hpp:49-61` | 4 角点（左上/右上/右下/左下）、large、class_id、confidence、bar_* 几何诊断 | 检测 → `lesson04_tracking` 关联/PnP |
| `PnpInput` / `PnpCorrespondence` | `include/tracking_state.hpp:35-65` | 4 组物点/像点、模型来源/尺寸/版本、校验标志 | `update_lightbar_track` 组装 |
| `PnpResult` / `PnpCandidate` / `PnpPose` | `include/tracking_state.hpp:67-115` | 全部 IPPE 候选、rvec/tvec、残差、ambiguity；CENTER 位姿 | `solve_pnp_observation` 产出 |
| `Target` | `include/types.hpp:64-94` | position/velocity、`motion`、range/height 平滑、`rotation`、`lateral_*`、`preferred_slot` | `update_lightbar_track` → 第五讲 |
| `TrackingState` | `include/tracking_state.hpp:214-266` | 全部跨帧状态与参数（详见第 3 节） | 每帧原地更新 |
| `MotionBank` / `TargetMotion` | `include/motion_predictor.hpp:35-152` | 线性/二次/正弦/整车四种运动模型 + 在线验证误差 | `lesson04_runtime` ←→ `lesson05_aiming` |
| `RotationEstimator` / `RotationEstimate` | `include/rotation_model.hpp:91-148` | 转轴 center、半径、ω、相位、四槽高度、`anchor_t` | 同上 |
| `TargetFilter` | `include/target_filter.hpp:19-52` | 各向异性噪声恒速卡尔曼（位置/速度、协方差） | `lesson04_runtime` |
| `Command` | `include/types.hpp:97-108` | control/shoot、yaw/pitch、target_distance、impact_facing、rotation_model_used | 第五讲 → 处理器门控 → IO |
| `ProcessedFrame` | `include/realtime_processor.hpp:15-32` | sequence、input、armors、tracking、command、roi_recovery、processing_ms、processed_at/completed_at、error | 处理器线程 → main |
| `VisionSendData` | ROS 消息（外部接口） | yaw/pitch(deg)、target_state、target_distance | `IoContext::write` → 仿真器/下位机 |
| `Config` | `io/config.hpp:6-34` | display/allow_fire/开火门限/标定/detection 策略/分辨率 | `load_config` → main/IO |
| `TrackingParameters` | `include/tracking_state.hpp:139-209` | 跟踪/预测/瞄准/coast/rotation/filter/model 参数 | `load_tracking_state` |

### 0.3 可执行入口

| 目标 | 源 | 说明 |
|---|---|---|
| `training` | `src/main.cpp:203` + `src/realtime_processor.cpp` | 唯一在线控制入口（ROS 收图→检测→跟踪→瞄准→发布） |
| `lesson04_demo` | `src/lesson04_demo.cpp` | 离线/回放分析工具，**不在控制链**（但会调用 `predict_target`/`project_prediction`） |
| 测试 | `test/*.cpp`（CMakeLists.txt 里有开关） | 不作为在线路径，本文只在"调用者"处标注 |

---

## 1. 主循环时序（文字版）

### 1.1 端到端阶段表

| # | 阶段 | 文件:行号 | 动作 | 关键数据结构 | 线程 |
|---|---|---|---|---|---|
| 1 | ROS 收图回调 | `lessons/lesson02_io.cpp:76-104` | `/image_raw` 回调：用 header.stamp 把 ROS 时钟映射到 steady；写 `latest_image_`、`image_pending_=true`，唤醒 `data_cv_` | `sensor_msgs::msg::Image` | IO spin 线程 |
| 2 | 云台反馈回调 | `lessons/lesson02_io.cpp:107-137` | `/vision_receive_data` 回调：yaw/pitch/roll→四元数，压入 `poses_`（最多保留约 1 s），更新 `latest_feedback_`/`last_feedback_time_` | `TimedPose`、`VisionRecvData` | IO spin 线程 |
| 3 | 取一帧 | `lessons/lesson02_io.cpp:178-319` | 等图/反馈（最多 10 ms）；检查反馈新鲜度≤500 ms、图像 stamp、图像年龄；`pose_at()` 插值出曝光时刻姿态；RGB→BGR clone；组 `SensorData` | `SensorData` | 主线程 |
| 4 | 主循环提交 | `src/main.cpp:301-321` | `devices.read()`→`current`；图像尺寸变化时 `processor.set_resolution()`；可选 `image_dumper.submit()`；`processor.submit(sequence,*current)` | `SensorData`、`Job` | 主线程 |
| 5 | 处理器收任务 | `src/realtime_processor.cpp:30-39` | 单槽 `pending_` 覆盖式入队（`overwritten_++`），`in_flight_=true`，`ready_.notify_one()` | `Job{sequence,input}` | 主线程→P 线程 |
| 6 | 处理器取任务 | `src/realtime_processor.cpp:104-123` | `ready_.wait` 取 `pending_`；复制 `calibration_`（含运行时分辨率） | `Job`、`CameraCalibration` | P 线程 |
| 7 | 检测入口 | `src/realtime_processor.cpp:127-128`→`lessons/lesson03_detection.cpp:542-550` | 根据环境变量 `RM_DETECTOR` 分派：opencv / pose / hybrid；返回 `std::vector<Armor>` | `Armor` | P 线程 |
| 8 | OpenCV 检测 | `lessons/lesson03_detection.cpp:300-352` | B/R 差分→严格阈值(70)→`findContours`→`minAreaRect`→灯条门限→配对→大板/跨板比例门限→NMS式贪心占用 | `LightBar`、`ArmorCandidate`、`Armor` | P 线程 |
| 9 | 角点精修（可选） | `lessons/lesson03_detection.cpp:204-217`→`src/lightbar_refine.cpp:82-217` | 在差分图上沿灯条长轴取 1D 剖面，用 50% 交点重定位端点；失败回退 minAreaRect 端点 | `LightBarRefineResult` | P 线程 |
| 10 | 远距低阈值兜底 | `lessons/lesson03_detection.cpp:327-351` | 严格阈值连续空检达 `RM_FAR_RECOVERY_FRAMES`（默认 12）后整帧用阈值 40 重检 | `std::array<cv::Mat,2>` | P 线程 |
| 11 | ROI 低阈值兜底 | `src/realtime_processor.cpp:136-165`→`lessons/lesson03_detection.cpp:505-526` | 整帧空检、已锁定、距离≤5 m、距上次成功>35 ms 时，以已锁板外扩框做 ROI 低阈值重检 | `cv::Rect`、`Armor` | P 线程 |
| 12 | 跟踪入口 | `src/realtime_processor.cpp:166-168`→`lessons/lesson04_tracking.cpp:338-343`→`src/lesson04_runtime.cpp:711-1227` | 先选板/关联，再 PnP，再滤波/预测，最终写 `TrackingState` | `TrackingState` | P 线程 |
| 13 | 选板/关联 | `src/lesson04_runtime.cpp:744-797` | 两遍选板：第一遍用锁定预测（匀速或整车旋转模型投影回图像）作关联锚点，门限 `association_gate_px`；失败则 `lose()` 后第二遍从图像中心重捕 | `Armor`、`cv::Point2f anchor` | P 线程 |
| 14 | PnP 观测组装 | `src/lesson04_runtime.cpp:798-810` | 按 large/small 取 `parameters.models[]` 原型，填当前 4 像点，`PnpOptions.max_reprojection_rmse_px=reprojection_limit_px`、`include_iterative=pnp_joint_selection` | `PnpInput`、`PnpOptions` | P 线程 |
| 15 | 多解 PnP | `lessons/lesson04_tracking.cpp:215-307` | `cv::solvePnPGeneric(...,SOLVEPNP_IPPE)` 取 2 解；每解做有限性/正深度/重投影 RMSE 评估；可选并入 `SOLVEPNP_ITERATIVE` | `PnpResult`、`PnpCandidate` | P 线程 |
| 16 | 候选排序/选解 | `src/lesson04_runtime.cpp:811-840`；联合支解 `845-937` | 分数 = 重投影 RMSE + 安装角先验(`normal_prior_weight_px`) + 与上一位姿连续性；`pnp_joint_selection` 时用泄漏积分+EMA 参考姿态做多帧选支 | `PnpCandidate`、`PnpBranchState` | P 线程 |
| 17 | 网格精修（可选） | `src/lesson04_runtime.cpp:946-991`→`refine_mesh` `143-254` | 以 PnP 位姿为种子，对灯条网格重投影做 LM（默认 20 次 × 6 参数，数值雅可比）；失败可回退近似位姿（`mesh_refine_fallback`） | `MeshFit{PnpPose,cost,rmse}` | P 线程 |
| 18 | 板心换算/量程门限 | `src/lesson04_runtime.cpp:992-1009` | `marker_pose_to_center()` 得 CENTER 位姿→参考系位置；`max_target_range_m` 丢弃远端伪观测 | `PnpPose`、`Target` | P 线程 |
| 19 | 位置/速度滤波 | `src/lesson04_runtime.cpp:1043-1068`→`src/target_filter.cpp:45-97` | 各向异性测量噪声恒速卡尔曼；旋转/换板帧只吸收不输出（`rotation_slot>=0` 或 `rotation_streak>15`） | `TargetFilter` | P 线程 |
| 20 | 运动模型库 | `src/lesson04_runtime.cpp:1069-1077`→`src/motion_predictor.cpp:240-265,519-575,601-655` | 用最近 `history_s`（2.6 s）观测拟合 Linear/Quadratic/Sinusoid/Turret，按"h 秒前预测当前"的验证误差在线选模型（带滞回与护栏） | `MotionObservation`、`MotionBank`、`TargetMotion` | P 线程 |
| 21 | 整车旋转估计 | `src/lesson04_runtime.cpp:1079-1097`→`src/rotation_model.cpp:98-529` | 每帧喂板心+板法线；拟合转轴/半径/ω/相位；失败时用 `last_rotation` latch（`latch_ms`） | `RotationEstimate`、`RotationEstimator` | P 线程 |
| 22 | 选板迟滞 | `src/lesson04_runtime.cpp:1098-1114` | 在命中名义时刻 0.22 s+`aim_slot_lookahead_s` 选最正对槽位，只有比当前槽位更正对 `aim_slot_hysteresis` 才换 | `Target::preferred_slot`、`aim_slot` | P 线程 |
| 23 | 短窗测速/状态机 | `src/lesson04_runtime.cpp:1121-1226` | innovation 判据（横向/沿视线分开）触发重捕；history 最小二乘测速；`confirm_frames`→TRACKING；更新 `stable_frames`、`observed`、`diagnostic` | `TrackSample`、`TrackPhase` | P 线程 |
| 24 | 第五讲（瞄准） | `src/realtime_processor.cpp:169-174`→`lessons/lesson05_aiming.cpp:122-246` | `image_age+aim_lead_s+lead_bias` 作为提前量；优先整车旋转模型选板，其次 `TargetMotion`，再回退匀速；弹道 `solve_ballistic`/`solve_ballistic_drag` 求 θ/t_flight（最多 30 次迭代） | `Target`、`BallisticSolution`、`Command` | P 线程 |
| 25 | 指令低通 | `src/realtime_processor.cpp:175-196` | yaw/pitch 一阶低通：静止 `α_yaw=0.30`、运动 `α_yaw=0.85`、pitch 恒 `0.30`；用于让"云台到位"门控稳定放行 | `cmd_yaw_/cmd_pitch_` | P 线程 |
| 26 | 开火请求门控（本科目层） | `src/realtime_processor.cpp:197-204` | `shoot = control && stable_frames>=fire_stable_frames && impact_facing>=fire_min_facing` | `Command::shoot` | P 线程 |
| 27 | 打包完成帧 | `src/realtime_processor.cpp:211-309` | 记 `processing_ms/processed_at`；写 `RM_AIM_LOG`；`completed_at`；`completed_=result`；`completed_cv_.notify_all()` | `ProcessedFrame` | P 线程 |
| 28 | 主循环取结果/发布 | `src/main.cpp:324-385` | `wait_latest(consumed,1ms)`（默认）或 `latest()`（回退）；`result_age≤150 ms` 且非 error 时 `devices.write(command)`；每个输入帧可重发；超 50 ms 无新结果保发（hold 时 shoot=false） | `Command` | 主线程 |
| 29 | IO 最终门控/发令 | `lessons/lesson02_io.cpp:321-455` | `can_control`（control、输入有效、AUTO_AIM、反馈新鲜、俯仰限位、distance>0）；`can_fire` 再叠加 `allow_fire`、有上一条指令、`gimbal_settled()`（实测角与指令角、指令跳变容差） | `VisionSendData`、`fire_control.hpp:19-32` | 主线程 |
| 30 | 发布 | `lessons/lesson02_io.cpp:408-442` | 填 yaw/pitch(deg)、target_state(0/1/2)、target_distance 后 `publish` 到 `/vision_send_data` | `VisionSendData` | 主线程 |
| 31 | 日志/预览（旁路） | `src/main.cpp:386-476` | 检测日志（`RM_DETECTION_LOG`）、预览（`display=true` 时 60 fps 预览+灯条检测+2D 投影）、`RM_TIMING_LOG` | `ProcessedFrame` | 主线程 |

### 1.2 文字版时序图

```text
[相机/仿真器] --/image_raw--> (IO spin线程 io:76-104)  latest_image_/image_pending_ (mutex_)
[云台/仿真器] --/vision_receive_data--> (IO spin线程 io:107-137) poses_/latest_feedback_
        │ data_cv_.notify_one()
        ▼
[主线程 M] main:301  devices.read() (io:178-319: 10ms wait + 新鲜度/pose插值/BGR clone)
   main:320  processor.submit(seq, SensorData)  ──mutex+ready_──►  [处理器线程 P]
   main:326  wait_latest(consumed, 1ms/50ms) ◄──completed_cv_──┐
   main:334  if result/new && age<=150ms: devices.write(command) ┤
   main:360  republish(last_result.command) on every input      │
   main:373  keepalive every 50ms (hold w/o shoot)              │
   main:386  JSON 日志; main:400 preview (detect+imshow)        │
                                                               │
[P] realtime_processor.cpp:104 取 Job; :127 split hint; :128 lesson03_detection     │
    :136 ROI 兜底; :166 lesson04_tracking → update_lightbar_track:711              │
        选板关联:744 → PnP:803 → solve_pnp:215 → 选解:811/845 → mesh:946          │
        → 板心/量程:992-1009 → 滤波:1043 → MotionBank:1069 → Rotation:1079         │
        → 选板迟滞:1098 → 重捕/测速:1121-1196 → 状态机:1202-1226                  │
    :169 lesson05_aiming:122 (模型选板/弹道/Command)                               │
    :175 低通 → :197 shoot 门控 → :211 计时 → :214 aim日志 → :301 completed_ ─────┘
        │
        ▼
[主线程] devices.write → io:321 can_control/can_fire(gimbal_settled) → io:442 publish /vision_send_data
[仿真器] 命中判定/射频冷却
```

### 1.3 旁路/失败分支（都影响地图上的控制流）

| 触发 | 处理 | 位置 |
|---|---|---|
| 无输入帧 | `read()` 返回 nullopt，主循环继续；不提交新任务；保发由 50 ms 定时器维持 | `lessons/lesson02_io.cpp:202-207`；`src/main.cpp:373-385` |
| 检测为空 | 短时 `miss()` 用运动模型 coast（旋转 120 ms / 静止 100 ms / 运动 50 ms），超过阈值 `lose()+motion_bank.reset()` | `src/lesson04_runtime.cpp:70-122` |
| PnP 无可用候选 | `diagnostic="no feasible PnP candidate"`，保留 `current_pnp_observations`，走 `miss()`（2026-11-26 修复的 SIGSEGV 点） | `src/lesson04_runtime.cpp:939-945` |
| 网格精修失败 | 默认整帧 miss；`mesh_refine_fallback=true` 且距离≤2.6 m 且 PnP 自身合格时用近似位姿继续 | `src/lesson04_runtime.cpp:971-990` |
| 关联失败（有检测） | 第 0 遍 `lose()` 清状态并标记 `reacquired_this_frame`，第 1 遍从图像中心重选板 | `src/lesson04_runtime.cpp:785-792` |
| innovation 过大 | 横向跳变 > `max_speed_mps×dt` 或沿视线 >0.5 m 时 `lose()` 重捕 | `src/lesson04_runtime.cpp:1121-1140` |
| 单帧异常 | 捕获 `std::exception` → `result->error`、清空 armors/command（fail-closed，不下发控制） | `src/realtime_processor.cpp:206-210` |
| 结果过期/错误 | 主循环最多等 150 ms 图像年龄；过期不发布；超过 50 ms 无新结果时保发（默认重发上一条控制、`shoot=false`） | `src/main.cpp:330-385` |
| 最终安全门控失败 | `can_control/can_fire` 为假：发零 yaw/pitch、target_state=0，仿真器判停止 | `lessons/lesson02_io.cpp:361-431` |
| 进程退出 | `devices.write(Command{})`→`processor.stop()`→`devices.close()`（close 内再发 STOP+30 ms） | `src/main.cpp:481-483`；`lessons/lesson02_io.cpp:457-528` |

---

## 2. 关键函数索引表

> "热点"按**单帧开销/调用频率**估计：★★★=控制路径主开销或每帧多次循环；★★=每帧一次但有拟合并发；★=每帧一次但常数小；—=启动/边沿/诊断路径。

| 函数 | 文件:行号 | 输入 → 输出 | 被谁调用 | 热点 |
|---|---|---|---|---|
| `IoContext::open` | `lessons/lesson02_io.cpp:41` | 无 → void（建 node/订阅/发布/spin 线程） | `main:230` | — |
| `IoContext::read` | `lessons/lesson02_io.cpp:178` | 无 → `std::optional<SensorData>` | `main:302` | ★（10 ms wait+clone） |
| `IoContext::write` | `lessons/lesson02_io.cpp:321` | `Command` → 无（发布并更新 previous） | `main:336/357/369/381/481` | ★ |
| `pose_at` | `include/pose_history.hpp:11` | `deque<TimedPose>`+时间 → `optional<Quaterniond>` | `io::read:232` | ★ |
| `load_config` | `io/config.cpp:22` | yaml path → `Config` | `main:207` | — |
| `load_calibration` | `io/config.cpp:68` | `Config` → `CameraCalibration` | `main:208/314` | — |
| `RealtimeProcessor::submit` | `src/realtime_processor.cpp:30` | `(seq, SensorData)` → void（覆盖 pending） | `main:320` | ★ |
| `RealtimeProcessor::wait_latest` | `src/realtime_processor.cpp:56` | `(known_seq, timeout)` → `shared_ptr<const ProcessedFrame>` | `main:326` | ★ |
| `RealtimeProcessor::latest` | `src/realtime_processor.cpp:48` | 无 → 最近完成帧 | `main:328`（回退模式） | ★ |
| `RealtimeProcessor::stop` | `src/realtime_processor.cpp:76` | 无 → void（join+hybrid shutdown） | `main:482`、析构 | — |
| `RealtimeProcessor::run` | `src/realtime_processor.cpp:93` | 无 → worker 主循环 | 构造时 `thread_` | ★★★（循环体） |
| `lesson03_detection` | `lessons/lesson03_detection.cpp:542` | `cv::Mat` → `vector<Armor>` | `realtime_processor.cpp:128` | ★★★ |
| `detect_opencv` | `lessons/lesson03_detection.cpp:300` | `cv::Mat` → `vector<Armor>` | `lesson03_detection:546`、`lesson03_lightbars:502` | ★★★ |
| `pair_light_masks` | `lessons/lesson03_detection.cpp:120` | 双 mask+双差分图 → `vector<Armor>` | `detect_opencv:322`/`:351`、`lesson03_detection_roi:521` | ★★★（O(n²) 配对） |
| `refine_lightbar_endpoints` | `src/lightbar_refine.cpp:82` | 差分图+center/dir/length/width+options → `LightBarRefineResult` | `pair_light_masks:210` | ★★（仅开关开时） |
| `detect_pose` | `lessons/lesson03_detection.cpp:354` | `cv::Mat` → `vector<Armor>` | `lesson03_detection:547`（pose/hybrid） | ★★★（NN） |
| `hybrid_detection` | `src/hybrid_classifier.cpp:667` | `cv::Mat`+`HybridOptions` → `vector<Armor>` | `lesson03_detection:548` | ★★（async 控制路径不推理） |
| `lesson03_detection_roi` | `lessons/lesson03_detection.cpp:505` | `cv::Mat,Roi,threshold` → `vector<Armor>` | `realtime_processor.cpp:163` | ★★（仅兜底帧） |
| `configure_detection` | `lessons/lesson03_detection.cpp:528` | `DetectionOptions` → void | `main:212` | — |
| `set_rotation_split_hint` | `lessons/lesson03_detection.cpp:499` | bool → void（写全局） | `realtime_processor.cpp:127` | — |
| `lessons::lesson04_tracking` | `lessons/lesson04_tracking.cpp:338` | armors,t,imu_q,calib,state → `optional<Target>` | `realtime_processor.cpp:166` | ★（薄封装） |
| `update_lightbar_track` | `src/lesson04_runtime.cpp:711` | 同上（原地改 `TrackingState`） | `lesson04_tracking:341` | ★★★（核心状态机） |
| `solve_pnp_observation` | `lessons/lesson04_tracking.cpp:215` | `PnpInput,calib,options` → `PnpResult` | `update_lightbar_track:810` | ★★★（每帧 2-3 解） |
| `evaluate_pnp_candidate` | `lessons/lesson04_tracking.cpp:137` | `(input,calib,rvec,tvec,index)` → `PnpCandidate` | `solve_pnp_observation:252/260` | ★★（每候选） |
| `marker_pose_to_center` | `lessons/lesson04_tracking.cpp:309` | marker→CENTER 变换 | `update_lightbar_track:992` | ★ |
| `refine_mesh` | `src/lesson04_runtime.cpp:143` | model/armor/calib/R/params/seed → `optional<MeshFit>` | `update_lightbar_track:960/966` | ★★★（LM 迭代） |
| `update_lateral_model` | `src/lesson04_runtime.cpp:261` | state,t,next → 写 `Target::lateral_*` | `update_lightbar_track:1013` | ★★（仅开启时） |
| `TargetFilter::update` | `src/target_filter.cpp:45` | 测量位置+时间 → 更新 PD 协方差 | `update_lightbar_track:1059/1061` | ★ |
| `MotionBank::observe` | `src/motion_predictor.cpp:240` | `MotionObservation` → void | `update_lightbar_track:1077` | ★★ |
| `MotionBank::validate` | `src/motion_predictor.cpp:519` | 无 → 更新 4 模型验证误差（EMA） | `observe:261`（每 2 帧） | ★★★（4 次 fit） |
| `MotionBank::estimate` | `src/motion_predictor.cpp:601` | 无 → `optional<TargetMotion>`（选模型/护栏） | `observe:264` | ★★★（每帧 fit） |
| `MotionBank::fit` | `src/motion_predictor.cpp:320` | kind,cutoff → `optional<TargetMotion>` | `validate/estimate` | ★★★（含正弦搜索） |
| `MotionBank::points` | `src/motion_predictor.cpp:267` | cutoff/frame → 投影分量样本 | `fit:346` | ★★ |
| `TargetMotion::position_at` | `src/motion_predictor.cpp:185` | dt,forced_slot → `Eigen::Vector3d` | `aiming:173`、`miss:89`、`predict_target:1233` | ★ |
| `RotationEstimator::observe` | `src/rotation_model.cpp:98` | t,position,normal → void（trim+recompute） | `update_lightbar_track:1079` | ★★★ |
| `RotationEstimator::recompute` | `src/rotation_model.cpp:112` | 无 → 更新 `current_`/`last_reason_` | `observe:109` | ★★★（角速度网格+4 轮截尾） |
| `RotationEstimate::best_slot` | `src/rotation_model.cpp:53` | dt,origin → slot(+facing) | `runtime:1105`、`aiming:156` | ★ |
| `RotationEstimate::slot_center`/`slot_velocity` | `src/rotation_model.cpp:29`/`67` | dt,slot → `Vector3d` | `runtime/aiming` | ★ |
| `lesson05_aiming` | `lessons/lesson05_aiming.cpp:122` | target,t,bullet_speed,extra_lead,bias,lead_bias → `Command` | `realtime_processor.cpp:170` | ★★（≤30 次弹道迭代） |
| `solve_ballistic` | `lessons/lesson05_aiming.cpp:10` | speed,horizontal,height → `BallisticSolution` | `aiming:230` | ★ |
| `solve_ballistic_drag` | `lessons/lesson05_aiming.cpp:28` | +Cd/mass/dia → `BallisticSolution` | `aiming:228`（仅 `RM_BALLISTIC_DRAG`） | ★★★（RK4，默认关） |
| `gimbal_settled` | `include/fire_control.hpp:19` | command/previous/实测角/容差 → bool | `lesson02_io.cpp:376/391` | ★ |
| `predict_target` | `src/lesson04_runtime.cpp:1229` | state,horizon_ms → `optional<Vector3d>` | `lesson04_demo`、`project_prediction` | —（控制不消费） |
| `project_prediction` | `src/lesson04_runtime.cpp:1236` | state,calib,horizon → 4 个投影像点 | `main:458`（预览） | ★（仅预览） |
| `load_tracking_state` | `src/lesson04_runtime.cpp:321` | yaml path → `TrackingState`（含全部参数/模型/网格） | `realtime_processor.cpp:13` | —（启动一次） |
| `log_detection` | `src/main.cpp:105` | `ProcessedFrame` → JSON 行 | `main:388` | ★（每帧文件 IO） |
| `align_pose`/`verified_current_lights` | `src/main.cpp:76`/`51` | 预览对齐/编号回填 | `main:412-416` | ★（仅预览+hybrid 旧结果） |
```

---

## 3. 状态量与配置项映射

### 3.1 三个配置入口（先把"哪个 yaml 被谁读"说清楚）

| 入口 | 读取者 | 实际文件来源 | 说明 |
|---|---|---|---|
| 主配置（`Config`） | `load_config` `io/config.cpp:22` | `argv[1]`（默认 `configs/simulation.yaml`，`src/main.cpp:207`） | display/allow_fire/开火门限/标定/detection 策略/分辨率 |
| 跟踪配置（`TrackingState`） | `load_tracking_state` `src/lesson04_runtime.cpp:321` | 环境变量 `RM_TRACKING_CONFIG`，否则 `configs/lesson04.yaml`（`src/realtime_processor.cpp:11-14`） | 所有 `TrackingParameters`/`MotionBank`/`RotationParameters`/`TargetFilter`/`models` |
| 检测层旁路配置 | `runtime_config_path` `lessons/lesson03_detection.cpp:40-58` | `RM_CONFIG` → 否则从 `/proc/self/cmdline` 读 `argv[1]` → 否则相对路径回退 | 只读 `detection.lightbar_subpixel`、`split_merged_bars`、`hybrid_async` |

运行脚本实际接线：`scripts/run_realtime.sh:7,70-71` 设 `RM_TRACKING_CONFIG=configs/lesson05_tracking.yaml`；`experiments/bench.py:295,408` 同样以 `--tracking`（默认主 yaml）覆盖。**直接跑 `build/training` 不带环境变量会用 `configs/lesson04.yaml`**（见 6 节 R7）。

### 3.2 `TrackingParameters` 字段 ← yaml 键

> "yaml"列默认指 `configs/lesson05_tracking.yaml`（主配置）；"—"表示没有任何 YAML/环境变量入口（硬编码默认值）。

| TrackingState 字段（`tracking_state.hpp`） | yaml 键（`lesson05_tracking.yaml`） | 加载代码 | 实际消费者/备注 |
|---|---|---|---|
| `prediction_horizon_ms` :140 | `prediction_horizon_ms` :3 | `runtime:330` | **控制链不消费**；仅预览 `main:455,458` 和 `lesson04_demo` 用（见 6 R12） |
| `reprojection_limit_px` :141 | `reprojection_limit_px` :4 | `runtime:331` | PnP 残差门限 `runtime:808`、mesh 接受门限 `runtime:971` |
| `association_gate_px` :142 | `association_gate_px` :5 | `runtime:332` | 关联门限 `runtime:778` |
| `max_speed_mps` :143 | `max_speed_mps` :6 | `runtime:333` | 速度有效上限 `runtime:1066,1174`；innovation 横向上限 `runtime:1133` |
| `max_target_range_m` :148 | `max_target_range_m` :9 | `runtime:598` | 观测距离上限 `runtime:1003-1009` |
| `max_gap_s` :149 | `max_gap_s` :10 | `runtime:334` | 帧间隔超限则 `lose` `runtime:733` |
| `temp_lost_s` :150 | `temp_lost_s` :11 | `runtime:335` | TEMP_LOST→LOST `runtime:738`、`miss` `:114` |
| `velocity_window_s` :151 | `velocity_window_s` :12 | `runtime:336` | 短窗测速窗口 `runtime:1149` |
| `expected_model_normal_z` :152 | `expected_model_normal_z` :22 | `runtime:498` | PnP 排序先验 `runtime:824-829`、mesh 残差 `runtime:201-208` |
| `normal_prior_weight_px` :153 | `normal_prior_weight_px` :23 | `runtime:500` | 同上排序权重 `runtime:828` |
| `mesh_refinement_enabled` :154 | `mesh_refinement_enabled` :24 | `runtime:460`；env `RM_MESH_REFINEMENT` `:480` | `runtime:947` |
| `mesh_refine_fallback` :160 | `mesh_refine_fallback`（可选，缺省 false） | `runtime:461` | `runtime:975` |
| `mesh_refine_fallback_max_range_m` :161 | `mesh_refine_fallback_max_range_m`（可选） | `runtime:462` | `runtime:976` |
| `mesh_refine_max_iterations` :164 | `mesh_refine_max_iterations`（可选，默认 20） | `runtime:469`；env `:482` | `refine_mesh:217` |
| `mesh_refine_selected_only` :165 | `mesh_refine_candidates`（可选 all/selected_only，默认 all） | `runtime:471-477`；env `:486` | `runtime:958` |
| `mesh_refine_skip_frames` :166 | `mesh_refine_skip_frames`（可选，默认 1） | `runtime:478`；env `:484` | `runtime:951-955` |
| `mounting_constraint_weight_px` :167 | **—（硬编码 20）** | 无 | mesh 残差法向权重 `runtime:206-208`（与 `normal_prior_weight_px` 是两个不同旋钮，后者已接线） |
| `confirm_frames` :168 | `confirm_frames` :13 | `runtime:337` | DETECTING→TRACKING `runtime:1205` |
| `continuous_association` :169 | **—（硬编码 true）** | 仅 `test/lesson04_tracking_test.cpp:90`、`lesson04_demo.cpp:367` 能改 | `runtime:751` |
| `aim_lead_s` :171 | `aim_lead_ms` :18 | `runtime:449` | 第五讲提前量 `aiming:127-129` |
| `fire_stable_frames` :173 | `fire_stable_frames` :21（当前 0=不门控） | `runtime:450` | shoot 门控 `realtime_processor:203` |
| `coast_s` :175 | `coast_ms` :129 | `runtime:451` | 运动目标 coast `miss:85` |
| `coast_static_s` :179 | `coast_static_ms` :150 | `runtime:452` | 静止 coast `miss:80-85` |
| `coast_rotation_s` :182 | `coast_rotation_ms` :136 | `runtime:453` | 旋转 coast `miss:81` |
| `lateral_model_enabled` :184 | `lateral_model_enabled` :154 | `runtime:456` | `runtime:1010` |
| `lateral_window_s` :185 | `lateral_window_ms` :155 | `runtime:457` | `update_lateral_model:264` |
| `lateral_max_residual_m` :186 | `lateral_max_residual_mm` :156 | `runtime:458` | `update_lateral_model:308` |
| `rotation` :188 | `rotation_model.*` :162-187 | `runtime:383-433` | 见 3.3 |
| `aim_vertical_bias_m` :192 | `aim_vertical_bias_mm` :206 | `runtime:435` | `aiming:207` |
| `aim_lead_bias_s` :194 | `aim_lead_bias_ms` :214 | `runtime:436` | `aiming:129` |
| `aim_slot_hysteresis` :197 | `aim_slot_hysteresis` :217 | `runtime:437` | 选板迟滞 `runtime:1108` |
| `aim_slot_lookahead_s` :201 | `aim_slot_lookahead_ms` :221 | `runtime:438` | 名义命中时刻 `runtime:1102` |
| `pnp_joint_selection` :203 | `pnp_joint_selection` :225 | `runtime:439` | 联合选支 `runtime:845；同时传给 `PnpOptions.include_iterative` |
| `pnp_branch_margin_px` :204 | `pnp_branch_margin_px` :226 | `runtime:440` | `runtime:916` |
| `pnp_branch_switch_margin` :205 | `pnp_branch_switch_margin` :227 | `runtime:441` | `runtime:901` |
| `fire_min_facing` :207 | `fire_min_facing` :231 | `runtime:444` | shoot 门控 `realtime_processor:204`（见 6 R8：0.5 实际恒真） |
| `models` :208 | `models.small/large.*` :25-87 + `lamp_mesh_file` :88 | `runtime:523-571` | PnP 原型/网格精修 `runtime:798,143` |

### 3.3 子模块参数 ← yaml 键

| 参数结构（`include/…`） | 字段:行 | yaml 键（`lesson05_tracking.yaml`） | 加载代码 | 备注 |
|---|---|---|---|---|
| `MotionBank::Configuration` `motion_predictor.hpp:78-102` | `enabled`:79 | `motion_model.enabled`:98 | `runtime:343` | 关=整链回退匀速 |
| | `validation_horizon_s`:80 | `motion_model.validation_horizon_ms`:115 | `runtime:344` | |
| | `history_s`:81 | `motion_model.history_ms`:114 | `runtime:360` | 历史样本上限（2.6 s） |
| | `sinusoid_window_s`:86 | `motion_model.sinusoid_window_ms`:109 | `runtime:346` | |
| | `quadratic_window_s`:87 | `motion_model.quadratic_window_ms`（主 yaml 未写，默认 0.35） | `runtime:348` | |
| | `linear_window_s`:88 | **—** | 无 | 硬编码 0.10 |
| | `turret_window_s`:89 | **—** | 无 | 硬编码 0.65 |
| | `turret_enabled`:90 | `motion_model.turret`:125（false） | `runtime:350` | 见 6 R9：默认永不拟合 Turret |
| | `turret_min_rate`:91 | `motion_model.turret_min_rate_rad`（未写） | `runtime:351` | |
| | `turret_min_radius/max`:92-93 | **—** | 无 | 0.05/0.45 |
| | `switch_gate_m`:94 | `motion_model.switch_gate_m`（未写，默认 0.12） | `runtime:353` | 换板判据 |
| | `max_error_m`:97 | `motion_model.max_error_mm`:118 | `runtime:355` | |
| | `linear_improvement`:98 | **—** | 无 | 硬编码 0.80 |
| | `smooth_range`:101 | `motion_model.smooth_range`:123 | `runtime:362` | 控制弹道距离平滑（语义上挂在 motion_model 下） |
| `RotationParameters` `rotation_model.hpp:38-88` | `enabled`:39 | `rotation_model.enabled`:163 | `runtime:384` | |
| | `window_s`:40 | `rotation_model.window_ms`:164 | `runtime:385` | |
| | `min_window_s`:41 | `rotation_model.min_window_ms`:165 | `runtime:386` | |
| | `min_samples`:42 | `rotation_model.min_samples`:166 | `runtime:387` | |
| | `max_gap_s`:43 | `rotation_model.max_gap_ms`（未写，默认 0.25） | `runtime:396` | |
| | `nominal_radius`:45 | `rotation_model.nominal_radius_m`:167 | `runtime:388` | |
| | `radius_min/max`:46-47 | **—** | 无 | 0.14/0.32 |
| | `min_rate/max_rate`:48-49 | `rotation_model.min_rate_rad`:168/`max_rate_rad`:169 | `runtime:389-390` | |
| | `max_phase_residual_rad`:50 | `rotation_model.max_phase_residual_deg`:171 | `runtime:393` | |
| | `min_lateral_span_m`:51 | `rotation_model.min_lateral_span_mm`:170 | `runtime:391` | |
| | `max_normal_radial_angle_rad`:52 | **—** | 无 | **且在 `rotation_model.cpp` 中从未使用（死字段）** |
| | `min_normal_azimuth_span_deg`:56 | **—** | 无 | 硬编码 18°（`rotation_model.cpp:441`） |
| | `max_depth_deviation_m`:73 | `rotation_model.max_depth_deviation_mm`:180 | `runtime:397`；env `:406` | |
| | `phase_max_lateral_ratio`:78 | `rotation_model.phase_max_lateral_ratio`:183 | `runtime:399`；env `:408` | |
| | `max_lateral_outlier_run`:82 | `rotation_model.max_lateral_outlier_run`:185 | `runtime:401`；env `:410` | |
| | `latch_s`:87 | `rotation_model.latch_ms`:187 | `runtime:403`；env `:413` | |
| `TargetFilterParameters` `target_filter.hpp:19-28` | `lateral_sigma_m`:20 | `target_filter.lateral_sigma_mm`:141 | `runtime:577` | |
| | `depth_sigma_m`:21 | `target_filter.depth_sigma_mm`:142 | `runtime:579` | |
| | `accel_psd`:22 | `target_filter.accel_psd`:143 | `runtime:581` | |
| | `max_gap_s`:23 | `target_filter.max_gap_ms`:144 | `runtime:582` | |
| | `lateral_outlier_m`:27 | `target_filter.lateral_outlier_mm`:145 | `runtime:583` | 见 6 R5：滤波器速度输出被覆盖 |

### 3.4 `TrackingState` 运行期字段（非 YAML 参数）

| 字段:行 | 写入 | 读取/用途 |
|---|---|---|
| `current_pnp_observations`:216 | `runtime:943/982/994` | 诊断：`lesson04_demo`/测试；控制链不消费 |
| `phase`:217 | `runtime:1205`、`lose:54`、`miss:119` | 状态机；`realtime_processor:137` 用于 ROI 兜底条件 |
| `selected`:218 | `runtime:1215`；`lose:55` 清 | 关联锚点/预览/日志 |
| `center_pose_camera`/`model_pose_camera`:219-220 | `runtime:1216-1217` | 选板中心/预览投影/日志 |
| `target`:221 | `runtime:1213`；`lose:56` 清 | 控制输出源 |
| `reference_from_camera`/`camera_origin_reference`:222-223 | `runtime:1218-1219` | 前者用于 PnP 先验/日志；**后者只写不读（死字段）** |
| `history`:224 | `runtime:1148-1150`；`lose:57` 清 | 短窗速度拟合 |
| `motion_bank`:227 | `runtime:1069-1077`、`lose/`miss 的 reset | 运动模型估计 |
| `range_smoothed`/`height_smoothed`:230,232 | `runtime:1018-1026` | 弹道距离/高度平滑（换板不清） |
| `last_call`/`last_seen`:233 | `runtime:737/1214` | 帧间隔/coast 判据 |
| `generation`:234 | `runtime:1146` | 重捕计数（日志） |
| `confirmations`:235 | `lose:60`、`runtime:1202` | DETECTING→TRACKING |
| `observed`:236 | `runtime:715,1220`、`miss:107` | 控制链要求 `observed&&velocity_valid`（`realtime_processor:169`） |
| `velocity_valid`:237 | `runtime:1065,1152-1177,1194` | 控制链门控；旋转模型可补速度 |
| `reacquired_this_frame`:238 | `runtime:718,790,1137` | 清 `stable_frames` |
| `stable_frames`:241 | `runtime:1209-1212`、`miss:113` | shoot 门控 `realtime_processor:203`；注意 coast 早退不清零（见 6 R6） |
| `lateral_history`:243 | `runtime:1011-1012`、`lose:63` 清 | 横向正弦拟合 |
| `rotation_estimator`:245 | `runtime:1079` | 整车旋转估计 |
| `last_rotation`:249 | `runtime:1082/1095` | latch（`latch_ms`） |
| `target_filter`:253 | `runtime:1059/1061`、`lose:67` reset | 位置滤波（速度输出被覆盖） |
| `rotation_streak`:256 | `runtime:1083/1096`、`lose:66` | 区分真旋转/偶发误判（`runtime:1055`） |
| `pnp_branch`:258 | `runtime:868-935`、`lose:68` | PnP 支解时序状态 |
| `aim_slot`:260 | `runtime:1099-1113` | 选板迟滞 |
| `mesh_refine_tick`:262 | `runtime:954` | 降频精修 |
| `mesh_refinement_used`/`mesh_reprojection_rmse_px`:263-264 | `runtime:717,987-988` | 诊断（demo/日志） |
| `diagnostic`:265 | 多处 | 日志 |

### 3.5 死配置 / 半死配置 / 未接线参数清单

**结论先说**：对 `configs/lesson05_tracking.yaml`（65 个键）和 `configs/simulation.yaml`（14 个键）逐一在源码检索，**没有"完全没被任何代码读取"的键**；但存在下列"读了但不起作用 / 默认配置下不可达 / 根本无 YAML 入口"的情况。

| 类别 | 键/参数 | 位置 | 实际行为 | 风险 |
|---|---|---|---|---|
| 半死（控制链不消费） | `prediction_horizon_ms: 250` | `lesson05_tracking.yaml:3`；`main.cpp:455,458`；`lesson04_demo` | 只影响预览投影与 demo，不影响 yaw/pitch/shoot | 低 |
| 死门控（阈值恒真） | `fire_min_facing: 0.5` | `lesson05_tracking.yaml:231`；`rotation_model.cpp:53-65`；`aiming:156-166`；`realtime_processor:204` | 四槽位均匀间隔时"最正对"板 facing≥cos45°≈0.707；迟滞再让 0.10 也仍有 ≥0.607 > 0.5 → 门控恒过 | 低（但会误导"已做朝向门控"的判断） |
| 默认配置下不可达 | `pnp_joint_selection: false` + `pnp_branch_margin_px/pnp_branch_switch_margin` | `yaml:225-227`；`runtime:845` | 关闭时 PnP 支解联合选解整段不执行，两个 margin 无效 | 低 |
| 默认配置下不可达 | `lateral_model_enabled: false` + `lateral_window_ms/lateral_max_residual_mm` | `yaml:154-156`；`runtime:1010` | 横向正弦模型不启用 | 低 |
| 默认配置下不可达 | `motion_model.turret: false` | `yaml:125`；`motion_predictor.cpp:322` | MotionBank 的 Turret fit 永不执行；`TargetMotion::slot_at` 只用于该分支（`motion_predictor.cpp:512`） | 低 |
| 半死（输出被覆盖） | `target_filter.accel_psd/max_gap/lateral_outlier` 等 | `yaml:140-145`；`runtime:1062-1067` 与 `1151-1178` | 滤波器位置输出参与后续；**速度输出先写入 `next.velocity`，随后被短窗最小二乘速度覆盖/清零**（见 6 R5） | 中 |
| 半死（开关默认关） | `detection.lightbar_subpixel: false`、`detection.split_merged_bars: false` | `simulation.yaml:23,26`；`lesson03_detection.cpp:66-118` | 精修/粘连再分割默认不生效；仅 env 可开 | 低 |
| 安全默认（非死） | `allow_fire: false` | `simulation.yaml:3`；`lesson02_io.cpp:375` | 仓库默认不发射；脚本/bench 用临时副本改 true（`run_realtime.sh:60-69`、`bench.py:363-369`） | 低（预期行为） |
| 默认策略下死代码 | `models.large` + `large_armor` 逻辑 | `yaml:57-87`；`lesson03_detection.cpp:266` | `max_bar_ratio>0` 时所有 large 候选在检测层被 continue 丢弃；opencv/hybrid 下 large 模型永不使用（pose 模式例外，见 `lesson03_detection.cpp:424`） | 低 |
| 双门控 | `aim_slot_hysteresis` | `yaml:217`；`runtime:1108`；`aiming:162` 硬编码 0.10 | YAML 调大后第二道 0.10 仍会限制换板 | 低 |
| 语义错位 | `motion_model.smooth_range` | `yaml:123`；`runtime:1021`；`aiming:191-199` | 弹道距离平滑参数藏在 motion_model 下；用 `configs/lesson04.yaml` 作 tracking 配置时该段不存在→默认 false→`Target::range_smoothed=0`（静默退回未平滑） | 低 |
| 完全未接线 | `mounting_constraint_weight_px` | `tracking_state.hpp:167`；`runtime:206-208` | mesh 法向残差权重硬编码 20，任何 YAML/env 都改不了 | 低 |
| 完全未接线 | `continuous_association` | `tracking_state.hpp:169`；`runtime:751` | 无 YAML/env 入口，只能测试/demo 改 | 低 |
| 完全未接线 | `MotionBank` `linear_window_s/turret_window_s/turret_min_radius/turret_max_radius/linear_improvement` | `motion_predictor.hpp:88-98` | 无 YAML/env 入口 | 低 |
| 完全未接线 | `RotationParameters.radius_min/radius_max/max_normal_radial_angle_rad/min_normal_azimuth_span_deg` | `rotation_model.hpp:46-56` | 无入口；其中 `max_normal_radial_angle_rad` 在 .cpp 中完全未使用 | 低 |
| 完全未接线 | `LightBarRefineOptions` 除 `enabled` 外全部字段 | `lightbar_refine.hpp:36-43` | `axis_step_px/half_width_px/width_samples/min_contrast/max_endpoint_shift_px/…` 均为编译期默认，YAML/env 不能调 | 低 |
| 死字段 | `camera_origin_reference` | `tracking_state.hpp:223`；`runtime:1219` | 只赋值，无读取 | 低 |
| 死常量 | `kArmorNormalTilt` | `rotation_model.hpp:36` | 无引用 | 低 |
| 隐式依赖 | `image_width/image_height` | `io/config.hpp:32-33`；`io/config.cpp:54-55,76-77` | 只作为 `calibration.width/height` 的初始值（角点边界/关联锚点/选板中心），**不改变相机内参**；运行时会被真实图像尺寸覆盖（`main:307-316`） | 低 |

---

## 4. 可插拔点（新算法应挂在哪里）

> 总原则：控制线程（P）的主入口是 `RealtimeProcessor::run`（`realtime_processor.cpp:93`）；所有在线算法都在其 `try` 块（`:124-210`）内、单帧同步调用。新增算法优先替换**函数级接口**而不是改数据流；跨帧状态必须放进 `TrackingState` 并注意 `result->tracking = tracking_`（`:168`）每帧深拷贝。

### 4.1 检测前端

- 现有签名：`std::vector<Armor> training::lesson03_detection(const cv::Mat& image)` — `lessons/lesson03_detection.cpp:542`；分派在 `:544-549`（`RM_DETECTOR` = opencv/pose/hybrid，非法值抛异常）。
- 现有实现：`detect_opencv` `:300`；`detect_pose` `:354`；`hybrid_detection` `src/hybrid_classifier.cpp:667`（几何=opencv + 异步 NN 编号）。
- 最小接入：
  1. 在 `lesson03_detection.cpp` 的匿名命名空间实现 `detect_xxx(const cv::Mat&) -> std::vector<Armor>`，在 `:546-548` 加一个 `if (mode=="xxx")` 分支（无需改 `main`/`RealtimeProcessor`）。
  2. 若新前端只想换"灯条→Armor 配对"：直接替换 `pair_light_masks` 的主体（`:120-298`）或替换 `detect_opencv` 中 `:322` 的调用；注意 `lesson03_detection_roi` `:505-526` 复用了 `pair_light_masks`，会一并生效。
  3. 若新前端需要注入 NN：仿照 `HybridOptions`（`include/hybrid_classifier.hpp:29-45`）的函数指针风格（`lightbars`/`pose`），在 `resolve_hybrid_options` `:470-495` 注入，离线测试可替换（`test/hybrid_classifier_test.cpp`）。
- 注意契约：`Armor::corners` 顺序必须是 左上/右上/右下/左下（`types.hpp:50`；`valid_armor` 还会验证 `corners[0].x<corners[1].x` 等），否则跟踪层直接丢检（`runtime:34-43`）。class_id/confidence 在控制链无消费者（`hybrid_classifier.hpp:12-21`）。

### 4.2 角点精修

- 现有签名：`LightBarRefineResult refine_lightbar_endpoints(const cv::Mat& difference, const cv::Point2f& center, const cv::Point2f& direction, float length, float width, const LightBarRefineOptions&)` — `include/lightbar_refine.hpp:60` / `src/lightbar_refine.cpp:82`。
- 调用点：`pair_light_masks` 内 `lesson03_detection.cpp:204-217`（在 `minAreaRect` 端点之后、`lights.push_back` `:218` 之前）；开关解析 `:66-90`（env `RM_LIGHTBAR_SUBPIXEL` > YAML `detection.lightbar_subpixel`）。
- 备选：位姿级精修 `refine_mesh`（`runtime:143`，在 PnP 之后对灯条网格 LM）；若新算法是"角点级"，改这里即可绕过 `refine_mesh` 的固定网格假设。
- 最小接入：新函数替换 `:210-211` 的 `refine_lightbar_endpoints` 调用，返回同样的 `top/bottom/length`；保持"失败回退原端点"的语义（`lightbar_refine.hpp:16-17`），否则检测输出会抖动。若要按 Armor 后处理（例如四点联合优化），在 `update_lightbar_track` 的 `:803-806` 填 `in.points[i].image_point_px` 之前改 `chosen->corners` 最省事（但注意 `association` 已用过角点中心）。

### 4.3 PnP 选解

- 现有签名：`PnpResult solve_pnp_observation(const PnpInput&, const CameraCalibration&, const PnpOptions&)` — `include/tracking_state.hpp:118-119` / `lessons/lesson04_tracking.cpp:215`；单候选评估 `evaluate_pnp_candidate` `:137`；可选迭代解在 `:256-263`；候选可用性/ambiguity 在 `:264-302`。
- 选解消费点：`update_lightbar_track` 的 `:811-840`（rank = RMSE + 法向先验 + 连续性），联合支解 `:845-937`（`PnpBranchState`）。
- 最小接入：
  1. 新求解器：实现同签名函数并在 `:810` 替换 `solve_pnp_observation`；候选把 `PnpCandidate` 填全（`include/tracking_state.hpp:67-80`）。
  2. 新打分：只改 `:823-830` 的 `rank` 计算；需要额外输入时加 `PnpOptions` 字段（`tracking_state.hpp:41-48`）并在 `runtime:807-809` 填值。
  3. 若要做"多帧/多解联合"：以 `PnpBranchState`（`tracking_state.hpp:104-110`）为模板，在 `:845-937` 内替换；注意 `ranks[64]` 上限（`runtime:814,834`）与 candidate 数量。
- 注意：`PnpInput` 每帧从 `models[size].prototype` 复制（`:803`），其中含字符串/版本字段；新增字段不影响控制但会增加每帧拷贝。

### 4.4 关联（选哪块板 → PnP）

- 现有位置：`update_lightbar_track` 的两遍循环 `runtime:744-797`；锚点计算 `:752-766`（匀速预测或 `rotation_tracked_position` `:675-692` 投影回图像）；门限 `association_gate_px` `:778`；第二遍重捕 `:785-792`。
- 独立辅助：`match_rotation_slot` `:695-708`（把观测匹配到旋转模型槽位）。
- 最小接入：替换 `:767-784` 内层候选选择（返回 `const Armor*`），保留外层"两遍 + `lose()`"的控制语义；新的关联度量若要更多状态，放进 `TrackingState`（已有 `selected`/`target`/`aim_slot`）。
- 注意：`valid_armor`（`runtime:34-43`）先过滤非法角点；`locked` 时只比较大/小（`:775`），不比较 class_id——若新关联想用分类，需要自行接受 hybrid 的 1-2 帧滞后。

### 4.5 滤波器

- 现有签名：`class TargetFilter`（`include/target_filter.hpp:30-52`）：`configure/update(measurement,t)/position_at(dt)/velocity()/position()`；实现 `src/target_filter.cpp:45-97`；参数从 YAML `target_filter.*`（`runtime:574-596`）；使用点 `runtime:1043-1068`。
- 最小接入：新增/替换滤波器类，保持 `update(measurement,t)` 与 `position()` 语义，替换 `runtime:1049-1067` 的调用；**如果新滤波器要输出速度**，必须同时替换 `runtime:1151-1178` 的短窗测速覆盖逻辑（或在其后合并），否则速度仍会被覆盖（见 6 R5）。`position_at()` 当前没有任何调用者，可删。
- 注意：旋转/换板帧只"吸收不输出"（`rotation_slot>=0 || rotation_streak>15`，`runtime:1055-1059`），更换时保持一致，否则旋转靶换板会被平滑成错误速度。

### 4.6 运动模型

- 现有签名：`MotionKind`（`include/motion_predictor.hpp:24`）、`TargetMotion::position_at(double dt,int forced_slot)`（`:63`）、`MotionBank::observe/current/estimate`（`:104-116`）；实现 `src/motion_predictor.cpp`；消费点 `runtime:1069-1077`、`1201`；第五讲 `aiming:172-177`。
- 最小接入（改动量从大到小）：
  1. 新模型：在 `MotionKind` 加枚举值 → `motion_kind_name` `:160-168` → `TargetMotion::position_at` `:185-227` 加 case → `MotionBank::fit` `:320-517` 加 case → `validate/estimate` 内的固定数组必须扩容（`motion_predictor.hpp:145-146` 的 `std::array<...,4>`、`.cpp:523-524,603-604,616` 的 `kinds`/`penalty` 都是 4 元硬编码）→ 在 `load_tracking_state` `runtime:341-379` 加配置键。
  2. 只换"模型选择策略"：改 `MotionBank::estimate` `:601-655`（保留 `fit` 与验证误差语义）。
  3. 只换预测器输出：在 `aiming` 的 `:172-177` 加分支，读 `TargetMotion` 新字段（字段定义 `include/motion_predictor.hpp:35-66`），并保持 `:176` 的"偏离匀速≤0.8 m"护栏。
- 注意：`TargetMotion` 必须显式给 `los/lateral/up` 基（`motion_predictor.hpp:37-39`），因为 `position_at` 用它们回合成三维点（`:226`）；模型必须带 `valid=false` 回退路径，否则会违反"模型故障不甩云台"的设计（`:66`、`aiming:174-176`）。

### 4.7 整车旋转模型

- 现有签名：`class RotationEstimator`（`include/rotation_model.hpp:121-148`）：`configure/reset/observe(t,position,normal)/estimate()/debug_string()`；`RotationEstimate` 提供 `slot_center/slot_normal/facing/best_slot/slot_velocity`（`:91-117`）；实现 `src/rotation_model.cpp:112-529`；消费点 `runtime:1079-1097`、`aiming:150-171`、`miss:91-104`（coast）、`runtime:675-692/1038-1041`（关联/槽位）。
- 最小接入：保持 `observe` 与 `RotationEstimate` 字段契约（尤其 `anchor_t` 是"拟合窗口最后一帧观测时间"），替换 `recompute` `:112-529`；或在 `runtime:1080-1097` 换估计器调用。新增字段（例如四槽可见概率）加在 `RotationEstimate`，消费端在 `aiming` 旋转分支 `:150-171`。
- 注意：`anchor_t` 的时间基准直接决定 `aiming:154` 的提前量（见 6 R1），改估计器时必须同步检查；`latch_s` 语义（`runtime:1084-1093`）也要保留，否则换板瞬间会丢控制。

### 4.8 选板

- 现有位置：处理器迟滞 `runtime:1098-1114`（名义命中时刻 = 0.22 s + `aim_slot_lookahead_s`；换板需新板更正对 `aim_slot_hysteresis`）；第五讲再选一次 `aiming:150-171`（`best_slot` + 硬编码 0.10 迟滞）；基础函数 `RotationEstimate::best_slot` `rotation_model.cpp:53-65`、`facing` `:45-51`。
- 最小接入：新策略实现为 `int select_slot(const RotationEstimate&, double dt, const Eigen::Vector3d& origin)`，替换 `runtime:1102-1113` 的 `best_slot()+hysteresis` 逻辑（写回 `Target::preferred_slot`），并删除/替换 `aiming:159-166` 的第二道 0.10 硬编码，保证只有一处迟滞。若策略需要历史上文（例如可见性/命中率），把字段加进 `Target` 或 `TrackingState`。
- 注意：`aim_slot` 在 `rotation` 无效时不更新（`runtime:1101`），`Target::preferred_slot` 默认 -1 表示不使用。

### 4.9 开火门控

- 现有两处：
  1. 科目层（P 线程）：`realtime_processor.cpp:197-204`（`stable_frames>=fire_stable_frames`、`impact_facing>=fire_min_facing`、`control`），配合 `stable_frames` 的维护 `runtime:1207-1212`。
  2. IO 安全层（主线程）：`lessons/lesson02_io.cpp:361-378`（`can_control` + `can_fire` = `allow_fire` + 上一条指令 + `gimbal_settled` `include/fire_control.hpp:19-32`）；反馈角来自 `latest_feedback_`（`lesson02_io.cpp:342-354`）。
- 最小接入：新门控条件放 `realtime_processor.cpp:201-204`（只依赖 tracking/target），或放 `lesson02_io.cpp:372-378`（需要实测姿态/模式/时间）。若需要新输入，沿 `Command`（`types.hpp:97-108`）加字段或加 `Config` 项（`io/config.hpp:6-34` + `io/config.cpp:22-64`），并在 `load_config` 校验。
- 注意：`can_fire` 里 `gimbal_settled` 的 `command_jump_tolerance` 必须 ≥ max(yaw_tol,pitch_tol)，否则函数直接 false（`fire_control.hpp:25-27`）；默认 `config.fire_command_jump_rad=0.05` `>0.016`（`simulation.yaml:7-9`）。另外 `previous_control_` 只在 `can_control` 时更新（`lesson02_io.cpp:446-454`），首帧永远不能开火，属于有意设计。

### 4.10 发布链路

- 现有：`RealtimeProcessor::wait_latest`（`realtime_processor.cpp:56-69`）以 `completed_cv_` 唤醒；`ProcessedFrame.completed_at/processed_at`（`realtime_processor.hpp:24-30`）用于延迟统计；主循环三种发布分支 `main:334-385`；最终 `devices.write` `lesson02_io.cpp:321-455`；消息填充 `:408-442`。
- 最小接入：
  1. 只在"指令下发前"加处理：在 `main:334-337` 的 `devices.write(result->command)` 前插入后处理（例如限幅/斜率限制/黑名单），不动线程模型。
  2. 换传输：新增 `CommandSink` 接口，替换 `IoContext::write` 调用点（`main:336/357/369/381/481`）；保留 `completed_at` 语义即可继续统计"解算完成→发布"。
  3. 改唤醒协议：只改 `wait_latest`/`completed_cv_` 与 `main:324-332` 的消费逻辑；注意 `in_flight_`（`realtime_processor.hpp:68-69`）的"无在途任务立即返回"语义，避免主循环空等。
- 注意：`result_age<=150 ms`（`main:330,334`）与 keepalive `50 ms`（`main:283`）是安全边界；`RM_PUBLISH_WAKE=0` 回退旧路径（`main:243-283`、`352-359`），改动时必须两种模式都验证。

---

## 5. 线程 / 时序模型

### 5.1 线程清单

| 线程 | 创建位置 | 职责 | 生命周期/退出 |
|---|---|---|---|
| 主线程 M | `main` `src/main.cpp:203` | 读图→submit→等结果→发布→日志→预览；SIGINT/SIGTERM 置位 | 循环 `main:301`；退出 `:481-483` |
| IO spin 线程 | `lessons/lesson02_io.cpp:161-171`（`SingleThreadedExecutor` `:146-154`） | 执行 `/image_raw` `:76-104` 与 `/vision_receive_data` `:107-137` 回调；不跑算法 | `close()` 取消 executor、shutdown context、join `:490-504` |
| 处理器线程 P | `RealtimeProcessor` 构造 `realtime_processor.cpp:25`（`thread_(&RealtimeProcessor::run,this)`） | 检测→跟踪→PnP→滤波/预测→运动模型→瞄准→低通→shoot 门控→日志→完成帧 | `stop()` 置 `stopping_`+notify+join `:76-91`；析构再调用 |
| hybrid 分类 worker H | `src/hybrid_classifier.cpp:473-478`（懒启动） | 对"最新一帧"候选跑 640 pose 网络 + 颜色/几何融合，填 TTL 缓存；控制路径只查缓存 | `RealtimeProcessor::stop` 末尾 `realtime_processor.cpp:89-90`（仅 `RM_DETECTOR=hybrid`）→ `hybrid_classifier_shutdown` `hybrid_classifier.cpp:624-638`；单例析构兜底 |
| ImageDumper 线程 D | `src/main.cpp:140`（仅 `RM_IMAGE_DUMP` 设置时） | 有界队列（8 帧）JPEG 落盘 | 析构置 `stopping_`+notify+join `main:142-149` |
| OpenCV 内部线程池 | `cv::setNumThreads(2)` `src/main.cpp:204` | OpenCV 内部并行上限 2 | 进程级 |
| （外部）仿真器 / pose_gpu_server | 仓库外 | 相机/云台/命中判定；hybrid 的 NN 服务 | 由脚本管理 |

### 5.2 锁、队列、唤醒机制

| 共享对象 | 保护 | 生产者→消费者 | 容量/丢弃策略 | 唤醒 |
|---|---|---|---|---|
| `latest_image_`+`image_pending_` | `IoContext::mutex_` | ROS 回调→`read` | 单槽，新图覆盖旧图（`lessons/lesson02_io.cpp:97-102`） | `data_cv_.notify_one()` `:103` |
| `latest_feedback_`+`poses_` | 同上 | ROS 回调→`read` | 反馈单槽；`poses_` 约保留 1 s（`:129-131`） | 同上 `:136` |
| `pending_` Job | `RealtimeProcessor::mutex_` | `submit`→`run` | **单槽覆盖**；覆盖计数 `overwritten_`（`realtime_processor.cpp:34-37`） | `ready_.notify_one()` `:38` |
| `completed_` | 同上 | `run`→`latest/wait_latest` | 单槽，新结果覆盖旧结果；旧 shared_ptr 由主线程持有 | `completed_cv_.notify_all()` `:309` |
| `in_flight_` | 同上 | submit/run 维护 | 布尔；`wait_latest` 用它避免空等（`:59-61`） | 同上 |
| ImageDumper `queue_` | `ImageDumper::mutex_` | 主线程→D 线程 | `deque` 上限 8，满丢最旧（`main:156-163`） | `ready_.notify_one()` `:164` |
| hybrid `pending_job_`/TTL cache | `HybridClassifier::mutex_` | P 线程→H 线程 | 单槽覆盖（`hybrid_classifier.cpp:419-424`），drop 计数 | `ready_.notify_one()` `:434` |
| `previous_control_` | `IoContext::mutex_`（读时） | `write` 内更新 | 单槽；超过 `control_gap_hold_ms` 清空（`lesson02_io.cpp:446-454`） | — |
| `g_rotation_split_hint`/`consecutive_empty` | **无锁（全局）** | P 线程写/两线程读 | bool / int | —（见 6 R2） |

### 5.3 延迟来源分解（从曝光到弹丸）

| 段 | 来源 | 代码/证据 | 量级/备注 |
|---|---|---|---|
| ① 曝光→read() 可见 | 仿真相机渲染/ROS DDS 传输；回调里 `node_->now()-stamp` 修正时基（>5 s 回退接收时刻） | `lessons/lesson02_io.cpp:80-96` | 文档实测 34.3 ms（`docs/round22_latency_detection_research.md:7-9`，hyb3m 2×20 s） |
| ② read() 等待/门控 | 无图时最多等 10 ms；反馈缺失/过期、图像 stamp 重复、pose 插值超差都会整帧丢弃 | `lesson02_io.cpp:22,193-233`；`include/pose_history.hpp:15-28` | 量化到 10 ms 档；快于 10 ms 的帧可能被单槽覆盖 |
| ③ 图像拷贝 | RGB→BGR `cvtColor` 或 `clone` 1440×1080×3（≈4.7 MB） | `lesson02_io.cpp:269-285` | 毫秒级 |
| ④ submit→P 唤醒 | mutex+condition_variable，µs 级 | `realtime_processor.cpp:30-39,104-114` | — |
| ⑤ 检测 | `split`+2×subtract+threshold+findContours+minAreaRect+配对（O(n²)）；远距兜底会重跑一次低阈值路径；hybrid 异步时不推理，但相机会话仍有 2-4 ms 预览检测（仅 display=true 时在主线程） | `lesson03_detection.cpp:300-352,120-298`；`docs/round22…` 预览检测 2–4 ms | 主耗时之一；灯条多/噪声大时上不封顶 |
| ⑥ PnP | `solvePnPGeneric(IPPE)` + 每候选 `validate_calibration/validate_geometry`（含 SVD）+`projectPoints`；可选 iterative | `lesson04_tracking.cpp:147,226-229,238-254` | 几十 µs~数百 µs；校验每帧/每候选重复 |
| ⑦ 网格精修 | 20 次 LM × 12 次残差求值 × 2 条灯条 `projectPoints`；默认精修**所有候选**（`mesh_refine_selected_only` 默认 false），高光/近距更慢 | `runtime:143-254,947-990`；`lesson05_tracking.yaml:24-24`（只开 enabled，未设 candidates） | **p50/p99 主嫌疑**；W3 旋钮 `mesh_refine_*`（`runtime:467-497`） |
| ⑧ 运动模型 | 每 2 帧 `validate` 对 4 种模型各 `fit`（正弦搜索 25+15 次拟合）；每帧 `estimate` 再 fit 一次；每次 fit 含 `thin`/多项式/正弦解 | `motion_predictor.cpp:240-265,519-575,601-655,106-134` | 0.2–0.6 ms 量级（`docs/strategy_audit.md:92`） |
| ⑨ 旋转模型 | 每帧 `recompute`：2×17 个候选角速度 ×（展开+拟合）+4 轮截尾 LS+多次排序/中位数 | `rotation_model.cpp:112-529（候选搜索 `:308-337`、截尾 `:347-407`） | 与 ⑧ 叠加推高 p99 |
| ⑩ 滤波/预测/瞄准 | Kalman（3×3/6×6）、`lesson05_aiming` ≤30 次弹道迭代（drag 时每次 81×40×RK4，默认关） | `target_filter.cpp:45-97`；`lesson05_aiming.cpp:144-244` | 常规 µs~百 µs；`RM_BALLISTIC_DRAG=1` 可到 10–50 ms 无保护（`docs/strategy_audit.md:95`） |
| ⑪ 帧尾日志 | `RM_AIM_LOG` 开启时每帧 1–2 KB JSON，含 `rotation_estimator.debug_string()`/`motion_bank.debug_string()`；在 `processed_at` 之后、`completed_at` 之前 | `realtime_processor.cpp:211-300`（`processing_ms` 不含它）；每 100 帧 flush `:299` | 抬高 `solve→publish`，不抬高 `processing_ms`——对比指标时必须看 `completed_at` |
| ⑫ 完成→发布 | `wait_latest` 被 notify 唤醒；默认 `RM_PUBLISH_WAKE=1`；旧路径要等下一帧 `read()`（额外 7–11 ms） | `realtime_processor.cpp:301-309`；`main:322-328`；`main.cpp:244-250` | 文档实测 `solve→publish` 9.1 ms p50/19.6 ms p90（`docs/round22…:7-9`） |
| ⑬ 发布/消息密度 | `devices.write` 同步 `publish` + gating + 浮点转换；默认每输入帧重发（`republish`）+ 50 ms keepalive | `main:334-385`；`lesson02_io.cpp:408-442` | 近静止消息间隔 = 处理周期（注释 ~28 ms）→ 仿真射频冷却 ~100 ms 被量化（`main.cpp:262-268`） |
| ⑭ 云台/击发 | `gimbal_settled` 需要实测角进入容差；`previous_control_` 首帧/中断后需重新武装 | `fire_control.hpp:19-32`；`lesson02_io.cpp:372-378,443-454` | 决定 `can_fire`；`aim_lead_bias_ms=45` 就是为未补偿的链路延迟打的补丁（`yaml:207-214`） |
| ⑮ 显示旁路 | `display=true` 时主线程每帧做 `imshow`+`waitKey(1)`，还可能在主线程重跑检测（`main:400-476`）；`cv::waitKey` 阻塞会推迟下一次 `read/submit` | `main:400-476`；`main.cpp:231-234` | 默认配置 `display:true`，无头环境还会 `namedWindow` 抛异常 |

总预算参考：`docs/round22_latency_detection_research.md:7-9` 记录"采集→read 34.3 ms；read→解算 27.2 ms；解算→发布 9.1/19.6 ms；合计≈70.6 ms"，其中最后一段完全不在 `image_age` 里（`strategy_audit.md:98`）——这是 `aim_lead/bias` 之外的未补偿方差。

### 5.4 发布路径的三种模式（默认行为必须看清）

| 模式 | 触发 | 行为 | 代码 |
|---|---|---|---|
| completion-wake + input-frame republish（**默认**） | `RM_PUBLISH_WAKE` 未设/≠0 且 `RM_PUBLISH_REPUBLISH` 未设/≠0 | `wait_latest(consumed, 1 ms)` 等新结果；有新结果立即发；每读到输入帧再重发 `last_result->command`（`result_age≤150 ms` 时含 `shoot`） | `main:247-283,325-331,360-372` |
| completion-wake（每结果一次） | `RM_PUBLISH_REPUBLISH=0` | 每结果只发一次，等待 `RM_PUBLISH_WAIT_MS`（默认 50 ms） | `main:247-283,334-351` |
| legacy read-then-latest | `RM_PUBLISH_WAKE=0` | 非阻塞取 `latest()`；在每次输入帧重发当前结果（旧行为，含 stale shoot） | `main:243-250,352-359` |

keepalive：默认 `RM_PUBLISH_KEEPALIVE=hold`，>50 ms 无新结果时重发上一条控制但 `shoot=false`；`=stop` 时发零指令（`main:251-256,373-385`）。

---

## 6. 静态风险清单（潜在 bug / 死代码 / 未接线参数 / 竞态）

> 严重度定义：**高**=会导致控制失效/崩溃/数据损坏或系统性脱靶；**中**=在特定场景明显影响命中/延迟/可维护性；**低**=死代码/文档/边角。

| # | 严重度 | 类别 | 位置 | 证据/推导 | 影响与建议 |
|---|---|---|---|---|---|
| R1 | **中**（疑似系统性脱靶） | 时间基准 double count | `lessons/lesson05_aiming.cpp:154` vs `:125-129`；`src/rotation_model.cpp:456,521`；`src/lesson04_runtime.cpp:1079` | `rotation.anchor_t = 最新观测的图像时间`（`rotation_model.cpp:456`）；`from_anchor = (Clock::now - anchor_t) + impact_lead`，而 `impact_lead = image_age + lead + flight`，且 `image_age = Clock::now - timestamp ≈ now-anchor` → 旋转路径提前量比线性路径多算一个 `image_age`（约 20–40 ms） | 旋转靶命中的相位/提前量系统性偏大；建议改为 `from_anchor = (now-anchor) + lead + flight`（即 `impact_lead - image_age`），并加单元测试：`anchor_t=now、timestamp=now-30ms` 时 `from_anchor` 应≈`lead+flight+30ms`。注意该式对 `latch` 的旧 anchor 也成立（旧 anchor 的 staleness 已含在 `now-anchor`）。需闭环 A/B 后再改，因为 `aim_lead_bias_ms=45` 可能部分掩盖了该误差 |
| R2 | **中高** | 数据竞争 | `lessons/lesson03_detection.cpp:113,321,499`（`g_rotation_split_hint`、`consecutive_empty`、setter） | 处理器线程写 `g_rotation_split_hint` 并调用检测（`realtime_processor.cpp:127-128`）；主线程预览在 `display=true` 时也调用 `detect_opencv`（`main.cpp:407-408`→`lesson03_lightbars:501`→`detect_opencv:300`），两条线程同时读写同一非原子全局；`consecutive_empty` 在两条线程里 ++/清零，远距兜底帧数会被预览线程"偷跑" | UB（C++ 数据竞争）+ 检测行为不确定（同样输入可能不同结果）。建议：把检测做成无全局状态的类/加线程局部状态，或预览改用独立函数；至少把两个变量改成 `std::atomic` 并明确预览不写 `consecutive_empty` |
| R3 | **高**（可用性） | 异常无降级 | `src/realtime_processor.cpp:124-210`（try）、`main.cpp:386-393`（仅 stderr 提示） | 检测/pose/socket/非法 `RM_DETECTOR` 任一异常→`result->error`、清空 command，控制完全中断；`pose_inference` 选定后端后不回退（`include/pose_inference.hpp:5-11` 注释/设计） | 现场表现为"检测不可用"直到人工处理；建议加后端健康状态机（连续 N 帧失败→opencv/CPU）并在主循环打印明确原因 |
| R4 | **中** | 线程无兜底 | `src/realtime_processor.cpp:104-311`（`run` 无外层 catch；aim 日志 `:214-300` 在 try 之外）、`main.cpp:386-393`（无 P 线程存活检测） | `bad_alloc`/序列化异常会逃出线程→`std::terminate`；主线程只靠 `result_age>150 ms` 静默零指令 | 现场像"丢失目标"；建议 `run` 外层 try/catch 并暴露 health 字段；aim 日志移出关键段或包裹 |
| R5 | **中** | 死输出/滤波失效 | `src/lesson04_runtime.cpp:1062-1067` 与 `:1151-1178` | 滤波器速度写入 `next.velocity` 后，`:1152` 无条件 `velocity_valid=false`，随后短窗最小二乘把 `next.velocity` 覆盖；历史不足时 `:1176-1177` 清零 → **`TargetFilter::velocity()` 实际从未进入控制**；仅 `position()` 的平滑生效 | 速度相关参数（`accel_psd` 等）调参无效；若想启用滤波速度，需在 `:1151-1178` 之后合并/替代。另：`lateral_outlier` 拒更新后滤波器会一直用预测值，若真实目标真的横移>80 mm 可能长期不更新（只在 `max_gap`/`lose` 才 reset）——建议加连续拒绝计数 |
| R6 | **中** | 门控状态保持 | `src/lesson04_runtime.cpp:86-110`（coast 早退）与 `miss:113`；`realtime_processor.cpp:201-204` | coast 成功分支在 `:109` 直接 return（`s.stable_frames=0` 在 `:113` 之后才执行），所以 coast 帧沿用上一帧 `stable_frames`/`velocity_valid`；若此时 `shoot` 已为真，coast 帧仍会请求开火（射的是外推位置） | 对旋转靶是刻意设计（`:71-79` 注释），但静止/平移 coast 也会继承 shoot 请求；建议按目标类型区分 coast 的 shoot 资格，至少加日志统计 coast 帧开火比例 |
| R7 | **中** | 配置默认值漂移 | `src/realtime_processor.cpp:11-14` | 不设 `RM_TRACKING_CONFIG` 时加载 `configs/lesson04.yaml`：`aim_lead_ms` 缺省→头文件 25 ms（`tracking_state.hpp:171`）；`aim_vertical_bias`/`aim_lead_bias`/`fire_min_facing`/`rotation_model` 等全部走默认；`motion_model` 段不存在→`smooth_range=false`（`runtime:1021`）→弹道距离不平滑 | 与所有脚本/bench 口径不一致（脚本显式设 `RM_TRACKING_CONFIG`）；直接跑二进制会静默变差。建议启动日志打印实际 tracking 配置路径+sha（部分已打印参数 `runtime:604-649`） |
| R8 | **低** | 死门控 | `configs/lesson05_tracking.yaml:231`；`rotation_model.cpp:53-65`；`aiming:156-166`；`realtime_processor.cpp:204` | 四槽 90° 间隔，`best_slot` 取 max facing ≥cos45°≈0.707；`preferred_slot` 迟滞允许再降 0.10，仍 ≥0.607 > `fire_min_facing=0.5` → 门控恒真 | "旋转靶朝向门控"实际未筛选任何板；要真正生效需用 `impact_facing` 的更低阈值或按 `n·(-u)` 的绝对分布重标（先采样统计再定阈值） |
| R9 | **低** | 默认不可达/未接线 | `configs/lesson05_tracking.yaml:125`（`turret:false`）；`tracking_state.hpp:167,169`；`motion_predictor.hpp:88-98`；`rotation_model.hpp:46-56`；`lightbar_refine.hpp:36-43` | `MotionBank` Turret 分支默认永不执行；`mounting_constraint_weight_px`/`continuous_association`/`linear_window_s`/`turret_*`/`radius_min/max`/`min_normal_azimuth_span_deg`/`LightBarRefineOptions` 除 `enabled` 外均无 YAML/env 入口；`kArmorNormalTilt`、`camera_origin_reference`、`max_normal_radial_angle_rad` 未被使用 | 后续改进若以为"改 YAML 就能调"会浪费实验；建议把常用旋钮接线或标注"编译期常量" |
| R10 | **中** | 重复开火 | `src/main.cpp:360-372`（默认 `RM_PUBLISH_REPUBLISH=1`） | 每个输入帧重发 `last_result->command`（`result_age≤150 ms` 时含 `shoot=true`）；同一结果的 `shoot` 可能被发出多次；仿真器射频冷却（~100 ms）掩盖了这个行为 | 真机/新仿真器若没有冷却或按消息计数，可能连发；A/B 时须知道这是有意恢复 legacy 消息密度（`:262-268`），不是 bug。若怕风险，跑 `RM_PUBLISH_REPUBLISH=0` 对照 |
| R11 | **中** | 性能热点/默认开启 | `runtime:143-254,947-990`；`lesson05_tracking.yaml:24`（只有 `mesh_refinement_enabled:true`，未设 `mesh_refine_candidates`） | 默认精修"所有候选"×20 次 LM×12 残差/次，是 `processing_ms` 的主要可调开销（`docs/strategy_audit.md:183` 也指向 mesh 精修）；`W3` 旋钮（`runtime:467-497`）可降到 `selected_only`/更少迭代/跳帧 | p99 延迟与丢帧（`overwritten_`）风险；建议现场按 `RM_MESH_REFINE_*` 做 A/B 后固定 |
| R12 | **中** | 日志在关键路径 | `realtime_processor.cpp:214-300`（P 线程帧尾，在 `processed_at` 之后）；`main.cpp:386-393`（主线程，在 publish 之后）；`lesson02_io.cpp:381-406`（每次 write） | bench/run_assessment 默认开 `RM_AIM_LOG/RM_DETECTION_LOG/RM_TIMING_LOG/RM_IO_LOG`（`bench.py:409-412`）；aim 日志格式化+`debug_string` 分配会抬高 `solve→publish`，但 `processing_ms` 不含这段 → 指标口径混淆 | 性能敏感 A/B 应关日志；报告注明日志开关；长期可改异步日志 |
| R13 | **中** | 时间同步/丢帧静默 | `lessons/lesson02_io.cpp:86-96,116-120,210-233`；`include/pose_history.hpp:15-28` | 时基差>5 s 回退接收时刻；反馈/图像>500 ms 丢弃；`pose_at` 要求相邻姿态≤0.1 s 且外推≤30 ms，否则 `nullopt`→`read()` 返回 nullopt 且**无日志事件** | 反馈频率掉到<10 Hz 时整帧丢，控制靠 coast 撑 50–120 ms 后失效；建议统计 `read` 丢帧原因并暴露 |
| R14 | **中** | 硬编码安装角 | `lessons/lesson05_aiming.cpp:237`；`configs/simulation.yaml:34-38` | `pitch = 25° - theta` 硬编码 25°；与 `R_camera2gimbal` 的 25° 注释耦合，换云台/外参后系统性偏 1° 量级 | 垂直脱靶；建议从 `calibration.camera_to_gimbal` 推导安装俯仰或显式 YAML |
| R15 | **中** | 默认 display 的启动/延迟风险 | `configs/simulation.yaml:2`；`src/main.cpp:231-234`；`main.cpp:400-476` | 默认 `display:true`；无 DISPLAY 时 `namedWindow` 抛 `cv::Exception`（在 `devices.open` 之后，未捕获 → 进程退出且未发 STOP）；有显示时主线程预览检测+`imshow`+`waitKey` 推迟下一次 `submit` | 无头现场启动即崩/延迟变差；建议脚本检查 DISPLAY 或默认 `display:false` 的副本，main 捕获异常降级 |
| R16 | **低** | 未捕获解析异常 | `src/main.cpp:219` | `std::stod(getenv("RM_PREVIEW_FPS"))` 非法值抛 `std::invalid_argument/std::out_of_range`，main 未捕获 | 直接 terminate；建议 from_chars/捕获 |
| R17 | **低** | 每帧深拷贝 | `src/realtime_processor.cpp:168`（`result->tracking = tracking_`） | `TrackingState` 含 `parameters.models[*].lamp_meshes`（实测 4 条网格共 1216 个 `cv::Point3d`≈29 KB）、`motion_bank`/`rotation_estimator` 的 deque 上限 400/600 样本、`current_pnp_observations` 等；每帧整体复制+多次分配 | 数十 µs~数百 µs 的分配/拷贝；建议把 `parameters`（只读）移出每帧拷贝，或 `ProcessedFrame` 只带控制需要的字段 |
| R18 | **低** | 资源/统计 | `src/main.cpp:290,348-350,493-496`；`main.cpp:196-197`；`include/realtime_processor.hpp:71` | `write_times` 无上限（`publish_wait_ms` 上限 20 万）；ImageDumper `written_/dropped_` 从未输出；`overwritten_` 只在 500 轮打印一次 | 长跑内存增长/证据不足；建议限长或周期统计 |
| R19 | **低** | 语义错位/双门控 | `configs/lesson05_tracking.yaml:123`（`smooth_range` 在 motion_model 下）；`aiming:162` 硬编码 0.10 vs `runtime:1108` YAML 迟滞 | 距离平滑是弹道参数却挂在运动模型配置下；`aim_slot_hysteresis` 调大时第二道硬编码 0.10 仍限制换板 | 调参困惑；建议把 `smooth_range` 提到顶层或改名，并统一选板迟滞到一处 |
| R20 | **低** | 死代码/文档漂移 | `legacy docs：`docs/strategy_audit.md:120-123` 声称 `target_filter` 未读、`max_target_range_m` 未实现、`history` 恒 1.6 s；当前代码已分别接线 `runtime:574-596`、`:1003-1009`、`:360-361` | 旧审计/报告会误导改进者；以本文件行号为准 | 后续改代码时同步更新文档，避免基于过期结论做 A/B |
| R21 | **低** | hybrid 的收益/成本 | `src/hybrid_classifier.cpp:667`；`include/hybrid_classifier.hpp:12-21`；`runtime:771-776` | class_id/confidence 在关联/选板/开火中无消费者；控制几何与 opencv 相同；异步 worker 只在有缓存时回填编号，hybrid 的差异主要是异步推理的尾延迟/丢帧 | 不是 bug，但"检测更准→更高命中"的因果不成立；新算法若要利用分类，需要自己在 `4.4 关联/`4.8 选板接入 |
| R22 | **低** | 首次/中断开火武装 | `lessons/lesson02_io.cpp:372-378,443-454` | `can_fire` 需要 `previous_control_` 且角度收敛；首帧、控制中断>`control_gap_hold_ms` 后需要重新武装 | 丢帧后 1 帧不能开火，属预期安全设计，但评估 `can_fire` 比例时要算进去 |
| R23 | **低** | 量程门限覆盖 | `runtime:1003-1009` | `max_target_range_m` 只按 `next.position.norm()` 丢弃观测；缺失距离下限；近距（<0.5 m）伪板仍可能通过 | 极端近距伪观测风险；建议加最小距离/尺寸一致性门控 |
| R24 | **低** | 预测/日志口径 | `runtime:1229-1235`（`predict_target` 要求 `velocity_valid`+TRACKING）、`main:458` | 预览投影只在 `result->sequence==sequence` 时画，否则不画；`prediction_horizon_ms` 与真实 `aiming` 提前量无关 | 展示与实弹提前量不一致；不要用预览线解释命中 |

### 6.1 三个最值得优先处理的点（按"改进收益/风险"排序）

1. **R2 检测全局状态跨线程竞争**：改动小（局部化/原子化/预览独立检测），消除 UB 和行为不确定，且不影响算法指标。
2. **R1 旋转路径 `from_anchor` double count**：先写单元测试复现（用固定 `anchor_t`），再闭环 A/B；如果确认，预计旋转 yaw 提前量偏大 20–40 ms 对应的相位误差。
3. **R5 滤波器速度输出被覆盖**：如果改进目标是"换更好的速度估计器"，必须先解决 `:1151-1178` 的覆盖，否则新滤波器速度永远不生效。

---

## 7. 附录

### 7.1 环境变量开关（在线路径，按读取位置）

| 变量 | 读取位置 | 默认 | 影响 |
|---|---|---|---|
| `RM_DETECTOR` | main:216；detection:544；realtime_processor:15 | opencv | 检测后端；非法值每帧抛异常被捕获 |
| `RM_TRACKING_CONFIG` | realtime_processor:13 | configs/lesson04.yaml | 跟踪配置路径（脚本/bench 覆盖为 lesson05_tracking.yaml） |
| `RM_CONFIG` | detection:42 | 无 | 检测层旁路的 YAML 路径（优先于 /proc/self/cmdline） |
| `RM_PUBLISH_WAKE` | main:248 | 1 | 0=legacy 发布路径 |
| `RM_PUBLISH_REPUBLISH` | main:271 | 1 | 0=每结果只发一次 |
| `RM_PUBLISH_REPUBLISH_MS` | main:275 | 1 ms | republish 等待 tick（1–20） |
| `RM_PUBLISH_WAIT_MS` | main:258 | 50 ms | wake 但非 republish 的等待（5–500） |
| `RM_PUBLISH_KEEPALIVE` | main:254 | hold | `stop`=零指令 fail-closed |
| `RM_PREVIEW_FPS` | main:219 | 60 | 10–120，非法值抛异常 |
| `RM_AIM_LOG` | realtime_processor:95 | 关 | 每帧 aim JSON（帧尾，P 线程） |
| `RM_DETECTION_LOG`/`RM_TIMING_LOG`/`RM_IO_LOG` | main:223；main:464；lesson02_io:383 | 关 | 检测/时序/IO JSON |
| `RM_IMAGE_DUMP`/`RM_IMAGE_EVERY`/`RM_IMAGE_QUALITY` | main:130-136 | 关/2/90 | 原始图落盘 |
| `RM_TARGET_FILTER` | runtime:1049 | 1 | 关掉则用原始观测+短窗差分速度 |
| `RM_MESH_REFINEMENT`/`RM_MESH_REFINE_MAX_ITERATIONS`/`_CANDIDATES`/`_SKIP_FRAMES` | runtime:480-494 | 由 YAML/默认 | 网格精修预算 |
| `RM_ROTATION_MAX_DEPTH_DEV_M`/`_PHASE_MAX_LATERAL_RATIO`/`_MAX_LATERAL_OUTLIER_RUN`/`_LATCH_MS` | runtime:406-414 | 由 YAML/默认 | 旋转模型 A/B |
| `RM_BALLISTIC_DRAG`/`RM_BULLET_CD`/`RM_BULLET_MASS_KG`/`RM_BULLET_DIAMETER_M` | aiming:211-226 | 0/0.47/0.0032/0.017 | 阻力弹道；打开后可能 10–50 ms/帧 |
| `RM_LIGHTBAR_THRESHOLD` | detection:312-316 | 70 | 严格路径阈值（10–200） |
| `RM_FAR_RECOVERY`/`RM_FAR_RECOVERY_FRAMES` | detection:338-347 | 1/12 | 整帧低阈值兜底 |
| `RM_LIGHTBAR_SUBPIXEL`/`RM_SPLIT_MERGED` | detection:68,95 | 由 YAML | 角点精修/粘连分割 |
| `RM_ARMOR_RATIO_MAX`/`RM_ARMOR_SIZE_POLICY` | detection:531-539 | 由 YAML | 跨板伪配对策略 |
| `RM_HYBRID_*`（ASYNC/REUSE_CACHE/INFERENCE_BUDGET/MIN_CONF/MIN_MARGIN/CLAHE/CLAHE_CLIP/LOG） | detection:450-495；hybrid_classifier.cpp | 见 `include/hybrid_classifier.hpp:29-45` | hybrid 异步分类 |

### 7.2 重要硬编码常量/阈值（YAML 改不到的）

| 常量 | 值 | 位置 | 用途 |
|---|---|---|---|
| `kReadWait` | 10 ms | `lesson02_io.cpp:22` | read 无数据等待 |
| `kFeedbackTimeout` | 500 ms | `lesson02_io.cpp:21` | 反馈/图像新鲜度门限 |
| `kKeepalivePeriod` | 50 ms | `main.cpp:283` | 无新结果保发周期 |
| `recovery_needed` 阈值 | 35 ms | `realtime_processor.cpp:136-139` | ROI 兜底触发 |
| `roi_recovery_allowed` 距离 | ≤5.0 m | `realtime_processor.cpp:150` | ROI 兜底量程 |
| ROI margin / threshold | `max(28, w/2)` / 40.0 | `realtime_processor.cpp:158,163` | ROI 检测 |
| 低阈值兜底 | 40 | `lesson03_detection.cpp:350` | 远距兜底阈值 |
| 灯条门限 | area≥8、len≥6、宽≥1、长宽比 2.6–35、方向 y≥0.866 | `lesson03_detection.cpp:190-201` | 灯条筛选 |
| 配对门限 | length_ratio≥0.5、horizontal 1.2–4.5、vertical≤0.5、alignment≥0.906 | `lesson03_detection.cpp:239-241` | 配对 |
| 跨板比例门限 | `min_ratio_length_px=14` | `lesson03_detection.cpp:259-262` | 只在灯条≥14 px 时用 `max_bar_ratio` |
| PnP 校验 | calibration/geometry 每候选每次 | `lesson04_tracking.cpp:147,226-229` | 重复开销 |
| mesh LM | 数值雅可比 `1e-4`、λ 初值 0.01、默认 20 迭代 | `runtime:215-247` | 精修 |
| 旋转候选 | 角速度粗搜步长 0.5 rad/s（min_rate..max_rate） | `rotation_model.cpp:308-331` | recompute |
| 选板名义提前 | 0.22 s + lookahead | `runtime:1102` | 迟滞选板 |
| 第五讲迭代 | ≤30 次 / 收敛 1 ms | `lesson05_aiming.cpp:144,232` | 弹道+飞行时间耦合 |
| 安装俯仰 | 25° | `lesson05_aiming.cpp:237` | pitch 零点 |
| 枪口原点 | 由 `camera_to_gimbal_translation` 从 YAML 给 | `configs/simulation.yaml:39-47` | 弹道原点 |
| coast 值 | 50/100/120 ms（YAML 可改） | `lesson05_tracking.yaml:129,136,150` | 漏检外推 |

### 7.3 建议的后续验证/改造顺序（只读测绘视角）

1. **先加测试再改算法**：R1（`from_anchor`）、R5（滤波速度覆盖）都可以用现有 `test/lesson05_aiming_test.cpp`/`test/lesson04_tracking_test.cpp` 扩展出确定性单测；R2 可用两个线程同时调 `lesson03_detection` 的 TSan 测试。
2. **改 YAML 前先确认接线**：第 3.5 节的清单能直接回答"这个键到底有没有用"；特别是 `target_filter`/`mesh_refine_*`/`continuous_association`。
3. **性能 A/B 的固定口径**：`processing_ms` 不含 `completed_at` 之后的日志；`solve→publish` 用 `processed_at`；`result_ready→write` 用 `completed_at`（`main:342-347`）。日志全开/全关要分开报告（R12）。
4. **不要同时改 R1 + R6 + 发布模式**：三者都会改旋转/开火统计，混在一起无法归因；建议一次只动一项并锁定 tracking yaml sha。

### 7.4 与旧文档的差异（避免被过期结论误导）

| 旧文档结论 | 当前代码事实 | 证据 |
|---|---|---|
| "`target_filter.*` 从未读取，恒用默认 20/350/3.0/300/80" | 已读取并 `configure`（YAML 可选） | `runtime:573-596`；`configs/lesson05_tracking.yaml:140-145` |
| "`max_target_range_m` 没有实现" | 已实现：观测位置范数超过即丢弃 | `runtime:1003-1009`；`yaml:9` |
| "`history_s` 恒 1.6 s，`sinusoid_window_ms` 被截断" | 已支持 `motion_model.history_ms`；主 yaml 2.6 s | `runtime:360-361`；`yaml:114`；`motion_predictor.cpp:255-258,293` |
| "hybrid 与 opencv 控制行为同算法、class 无消费者" | 仍成立；异步 hybrid 只影响时延/编号回填 | `include/hybrid_classifier.hpp:12-21`；`runtime:771-776` |
| "`prediction_horizon_ms` 仅预览" | 仍成立 | 见 3.5 |
| "`kArmorNormalTilt` 死常量" | 仍成立 | `include/rotation_model.hpp:36` |
| 旧文档的行号（如 `strategy_audit.md` 的 `lesson05_aiming.cpp:125-136`、`realtime_processor.cpp:181-247`） | 当前源码已演进（aim 在 `122-246`，aim_log 在 `214-300`）；**引用旧文档时要按本文件行号重新核对** | — |

### 7.5 本次测绘未覆盖/未验证项

- 未编译、未运行、未做大样本性能测量：本文所有"耗时"数字来自代码结构或仓库内既有实测文档，已在表中标注来源；未标注来源的是结构性判断。
- 未展开 `src/lesson04_demo.cpp`、`src/pose_inference.cpp`（socket/ONNX 细节）、`src/hybrid_classifier.cpp` 全部 671 行、`simulation/` 仿真器；它们不在在线控制链或只作为后端。
- 未验证 `build/*` 二进制与当前源码是否同步（build 目录不在测绘范围，未读取）。
