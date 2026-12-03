# 仿真器环境矩阵与演示手册

> 审查对象：/home/minsu/RM/hnurmvision_edu（分支 round12-delivery，HEAD f03332a，工作区干净）。
> 审查范围：`simulation/simulator/src/config.rs`、`setup.rs`、`capture.rs`、`ros2/capture.rs`、`ros2/plugin.rs`、`training.rs`、`scoreboard.rs`、`score_model.rs`、`vision_fidelity.rs`、`ballistics.rs`、`simulation/simulator/config.toml`、`configs/simulation.yaml`、`configs/lesson05_tracking.yaml`、`experiments/bench.py`、`experiments/run_assessment.sh`、`include/tracking_state.hpp`、`src/lesson04_runtime.cpp`、`lessons/lesson03_detection.cpp`。
> 方法：只做静态审阅 + 既有证据汇编（grep/read）。审阅时现场有实时计时会话在跑（`/tmp/accept_20261126`），本文未启动仿真器、bench、编译或 GPU 命令，不产生新的计时/性能数据。
> 冻结输入（2026-11-26 20:39 实测 SHA-256 前缀）：`build/training 1578303…`、`simulation/simulator/target/release/daedalus 576ab07…`、`simulation/simulator/config.toml c357784…`、`configs/simulation.yaml 5f20628…`、`configs/lesson05_tracking.yaml 255e451…`。bench 每次运行都会把实际覆盖与全部输入哈希写进 `<out>/provenance.json`（`experiments/bench.py:351-386`），正式记录以它为准。

---

## 0. 三条结论（建议直接进最终验收报告）

1. **所谓“环境变量”全部是 `simulation/simulator/config.toml` 的 TOML 键，`bench.py --sim-set section.key=value` 只改写“本次输出目录里的 config 副本”，模拟器以该目录为 cwd 启动，因此“一次 bench 调用 = 一个全新仿真会话”，天然满足“改环境必须重启会话”。但 `--sim-set` 只校验键名存在（`bench.py:184-205`），不校验值合法性；值写错会让模拟器回退到代码默认值（`config.rs:318-371`，`[training] enabled=false`），表现为整个会话没有训练场景，只能判无效，必须在运行前人工核对 `provenance.json` 的 `sim_overrides`。**

2. **距离口径：名义距离 = `targets_x - observer.x` = `targets_x + 11.0`（`observer=(-11,0.01,0)`，`training.rs:44,50`）。正式验收三档是 3.0 / 4.5 / 6.0 m，即 `targets_x=-8.0 / -6.5 / -5.0`（`experiments/run_assessment.sh:28-32`）；相机光心到前装甲板 CENTER 实测约 2.65 m（3 m 档，`docs/lesson04_acceptance_report.md:50`）。可测上限不是 8 m：`max_target_range_m=8.0` 在 HEAD 上只有声明与 YAML 项（`include/tracking_state.hpp:148`、`configs/lesson05_tracking.yaml:9`），`load_tracking_state()` 从未读取、全仓库无使用点（`src/lesson04_runtime.cpp:290-409`），是**未接线的文档性上限**；真正限制是检测：6 m 小板装甲约 30 px（`config.toml:120-123` 实测 2921 帧零检出）、灯条只有 9–13 px 高 1 px 宽（`lessons/lesson03_detection.cpp:328-331`、`docs/round13_optimization_report.md:140`），4 m 才恢复稳定。演示建议：**近 3.0 m、中 4.5 m、远 6.0 m；8 m 只做负向演示**。

3. **分数比较必须在同一环境口径下、多 attempt 看 best/mean：**近静止 DPS 上限被“60 fps 渲染 × 100 ms 射频门”量化成约 100（单发 10 伤害 `simulation/simulator/config.toml:117` × 10 Hz `ros2/plugin.rs:564`），实测已到 90–92（`docs/round13_optimization_report.md:22,278`）；旋转靶有 **swept QueryFailure 环境上限（占发射 29–45%，不计伤害）**（`ballistics.rs:395-451,771-773`；`docs/round13_optimization_report.md:77-92`、`docs/round20_research_synthesis.md:79-80`），且同二进制同配置单轮 DPS 方差可达 16.9–25.3（`docs/part2a_optimization_report.md:174`）。因此环境演示不能与正式分数混表：环境项只给“检出率/命中率/图像证据”，分数一律标注“非正式口径”。

---

## 1. 机制：环境旋钮是什么、怎么改、何时生效

### 1.1 三层可调项

| 层 | 位置 | 改变方式 | 生效范围 |
|---|---|---|---|
| 仿真渲染/场景/物理 | `simulation/simulator/config.toml` | `bench.py --sim-set section.key=value`（写进 `<out>/config.toml`，不改仓库文件，`bench.py:353-357`） | 一次仿真会话 |
| 训练进程环境变量 | `RM_*` / `DAEDALUS_*` 等（见 §2.4） | `--env KEY=VALUE`（`bench.py:414-416`）或直接 export 后手工起进程 | 一次训练进程 |
| 会话/命令行参数 | `--detector/--scenes/--seconds/--attempts/--sim-yaml/--tracking/--record/--images/--observe-only/--lock/--sim/--binary/--domain-id` | bench 命令行 | 一次 bench 会话 |

`bench.py` 会先清掉从父 shell 继承的 `RM_/DAEDALUS_/TRAINING_*`（`bench.py:389-391`），所以**不要在 shell 里 export 实验用环境变量**，一律用 `--env` 注入，保证 provenance 可复现。

### 1.2 `--sim-set` 的真实语义（重要）

- 覆盖对象是**仓库** `simulation/simulator/config.toml` 的文本副本（`bench.py:356`），写入 `<out>/config.toml`（`:357`）。
- 模拟器以 `cwd=<out>` 启动（`bench.py:543`），`SimulationConfig::load()` 读 `"config.toml"`（`config.rs:318-323`），所以读到的是覆盖后的副本；训练器的 YAML 同样是 `<out>/simulation.yaml` 副本（`bench.py:358-366,545`）。
- 键不存在 → 直接 `SystemExit("unmatched config overrides")`（`bench.py:203-204`）；值非法 → 模拟器 TOML 解析失败，**静默回退代码默认值**（`config.rs:318-371`，默认 `[training] enabled=false`），会话没有训练场景，`F7/F9` 无输出，attempt 必判无效。
- 所有覆盖都写进 `provenance.json` 的 `sim_overrides`（`bench.py:375-386`），审计时逐项核对。

### 1.3 生效时机（“在线” vs “需重启”）

`ConfigPlugin` 的 config.toml 热重载只主动应用两项：`physics.substep_count` 与 `physics.fixed_hz`（`config.rs:421-451`）；其余字段只是替换 `SimulationConfig` 资源，是否“立刻生效”取决于消费点：

| 生效类型 | 含义 | 代表旋钮 | 能否热改 |
|---|---|---|---|
| A. 显式热重载 | 代码在重载时主动写引擎资源 | `physics.fixed_hz`、`physics.substep_count` | 能，但**禁止**（改变物理/判定） |
| B. 启动型 | 组件/资源在 Startup 或 Plugin::build 时一次性取走 | `render.*`、`vision.*`、`capture.*`、`camera.fov`、`window.present_mode`、`preview.enabled`、`training.enabled/observer/targets_x/targets_y/lane_spacing`、`projectile.cooldown`、`damage_per_hit` | 不能，需新会话 |
| C. 每帧/每次读取型 | 系统每 tick 读 `Res<SimulationConfig>` | `window.max_fps`、`vehicle.gimbal_rotation_speed`、`projectile.speed`、`training.translation_amplitude/period/solo_target/rotation_speed`、`hit_detection`（每次发射）、`hit_debug` | 能，但**禁止在计分窗口内改**（污染证据；`targets_x` 例外：靶车只在 spawn 时用，热改无效，必须重启） |

**纪律**：正式/对比会话只允许在 `--sim-set` 里改“场景参数（靶距/运动）”；`[render]/[vision]` 只在标注为环境演示时改；`[physics]/[vehicle]/[projectile]/[training] hit_detection/damage_per_hit` 任何情况下都不得为了让分数变好而改（属于改题/违规）。手工直接编辑仓库 `config.toml` 再跑非 bench 会话虽可生效，但会污染工作区且不受 provenance 保护，不建议。

---

## 2. 环境旋钮总表

列说明：**当前值** = 本仓库 `simulation/simulator/config.toml`（正式口径）；**代码默认** = config.toml 缺失/解析失败时的回退（`config.rs`），二者不同处要特别小心。**类型/范围** 中“无硬校验”表示代码只按 f32 使用、越界不会报错而是产生怪行为；“实测”给出仓库内已有证据。

### 2.1 渲染与成像（只改“相机看到什么”，不改物理/计分）

| 键 | 当前值 | 代码默认 | 类型/安全范围 | 生效时机 | 对相机图像的影响 | 对计分的影响 | 安全性判定 |
|---|---|---|---|---|---|---|---|
| `window.present_mode` | `"auto_vsync"` | `"auto_no_vsync"` | 字符串枚举（`auto_vsync/auto_no_vsync/fifo/fifo_relaxed/mailbox/immediate`，`main.rs:94-104`）；未知值回退 no_vsync | 启动（`main.rs:202-214`） | 只影响呈现节奏，不改像素 | 无直接 | 演示外不要动；切 vsync 会改变帧节奏→影响计时证据 |
| `window.max_fps` | `60.0` | `0.0`（不限帧） | >0 时钳到 10–240，0=不封顶（`main.rs:41-55`） | **每帧读取**（可热改） | 不改像素，改帧率/图像年龄 | 间接：帧率→控制时延、射频量化 | 正式口径固定 60；热改会破坏计时证据，禁止 |
| `render.illuminance` | `500.0` | `50.0` | f32，无硬校验（Bevy 平行光 lux） | 启动（`setup.rs:38-47`） | 环境亮度；实测 500→100 时全图灰度中位数 35.79→30.22（`submission/assessment_20261124_irK8Rd/render/summary.json`） | 不改物理；只通过检测间接影响 DPS | ✅ 低照度演示可用（标注非正式）；正式固定 500 |
| `render.shadows` | `false` | `false` | bool | 启动（`setup.rs:42-43`） | 开阴影贴图/接触阴影；实测全图平均亮度无显著变化（35.75 vs 35.79，同上） | 间接 | ✅ 阴影演示可用；正式固定 false |
| `render.main_camera_fxaa` | `false` | `false` | bool | 启动（`setup.rs:229-231`） | 只作用于主/预览相机；ROS2 构建里主相机 inactive、采集相机是 `Msaa::Off`（`setup.rs:209-215`、`capture.rs:59`）→ **对发布图无影响** | 无 | 纯显示项 |
| `preview.enabled` | `true` | `true` | bool | 启动（`capture.rs:81-123`） | 关掉就没有“采集图→窗口”的 blit，录屏/面板截图只剩 UI | 无直接 | 保持 true；关掉会毁掉录屏/截图证据 |
| `vision.armor_emissive_scale` | `3.0` | `1.0` | f32>0，无硬校验；1.0=不改，过≈4–5 会过曝 | 启动后一次性（车辆资源加载后 boost，`vision_fidelity.rs:31-64`；`main.rs:343-347`） | 只乘车辆材质的自发光项：灯条灰峰 ~142→~195（`vision_fidelity.rs:18-30`）；不影响几何/碰撞盒/规则 | 无直接（只影响检测难度） | ✅ 调低=更难（1.0 时传统阈值 150 不触发，检测退化失真）；调高=比真实更容易（失真）。正式固定 3.0 |
| `vision.bloom_intensity` | `0.0` | `0.0` | f32≥0；≤0 不挂 Bloom（`capture.rs:65-72`） | 启动（采集相机 Startup） | 只在“采集相机”上做辉光后处理，渲染到采集 texture：**预览/录屏/发布图都能看到**（ROS2 构建）；>0 时灯条外扩，相邻灯条可能粘连（仓库已记录 >55° 内侧灯条被辉光粘成一块，`configs/simulation.yaml:24-26`） | 无直接 | ⚠️ 演示项；预期旋转靶换板/伪配对风险↑，仓库内**无闭环实测数字**，必须配 `--images` 留帧证据 |
| `vision.noise_sigma` | `2.0` | `0.0` | f32 灰度级（DN）≥0；0=不改 | 启动（`RosCaptureContext` 在 Plugin build 时取，`ros2/plugin.rs:574`） | **只加在发布路径**（`ros2/capture.rs:61-86`，Box-Muller+AVX2，`vision_fidelity.rs:66-144`）：预览/录屏**看不到**，检测器看得到；按帧时间戳做种子（可复现） | 无直接 | ✅ 可演示；>0 时角点抖动↑（现有 PnP 距离噪声已 ±0.35 m@4.5 m，`docs/lightbar_subpixel.md:16`）。正式固定 2.0 |
| `capture.color.width/height` | `1440/1080` | `1440/1080` | u32；无校验 | 启动（`ros2/plugin.rs:546-551` 建 CaptureBundle） | 发布分辨率；ROS `CameraInfo.fx` 由 width+`camera.fov` 现算（`capture.rs:148-167`、`ros2/capture.rs:207-226`） | **间接且危险**：训练侧内参固定来自 `configs/simulation.yaml:29-31`（fx=1303.675/cx=720/cy=540），分辨率改了而 YAML 没改 → PnP 距离/角度全错（运行时只打印警告并改宽高，`src/main.cpp:246-256`） | ❌ 禁止用于计分/距离实验；只允许定性看分辨率效果，且必须同时改 YAML 内参（超出本文范围） |
| `camera.fov` | `45.0` | `45.0` | f32 度；无校验 | 启动（`setup.rs:216-221`、`ros2/plugin.rs:545`） | 决定采集 FOV 与 `CameraInfo`；改它等于改相机内参 | 间接且危险（同分辨率） | ❌ 禁止改 |
| `capture.depth.*`、`livox_ros.*` | depth 1280×720/near0.1/far80；`livox enabled=false` | depth 640×480/near0.1/far80；enabled=true | u32/f32 | 启动（`ros2/plugin.rs:552-557,596-614`） | 只出深度/点云，自瞄链路不用 | 无 | 保持默认（关）；打开会加渲染开销影响计时 |
| `debug.egui/inspector/diagnostics` | 全 false | 全 false | bool | 启动（`main.rs:235-240,350-355`） | 开 egui/inspector 降 FPS；diagnostics 打印帧率 | 无 | 只在调试用；计时会话保持 false |
| `power_rune.*` | mode large/delay1.0/auto_aim true/vision_test_pose true/emissive 2.5 | 同（emissive 默认 1.0） | 混合 | 启动（`setup.rs:99-113,169-174`、`robomaster/power_rune/construct.rs:63,161`） | `training.enabled=true` 时训练场景不用这些位姿；能量机关仍会生成但不计分 | 无（训练考核） | 训练演示不要动 |

> 关于“window 分辨率”：`main.rs` 的 `WindowPlugin` 只设了 `present_mode`（`main.rs:216-228`），没有显式设 resolution；实测面板截图窗口像素为 **1600×900**（`submission/assessment_20261124_irK8Rd/render/*/static_1_panel.png` PNG 头）。窗口尺寸不属于考核口径，本文不列为可调环境项。

### 2.2 训练场景/靶车/运动（改场景 = 改题，但正式验收本身就要按档切换）

| 键 | 当前值 | 代码默认 | 类型/安全范围 | 生效时机 | 对图像/计分的影响 | 安全性判定 |
|---|---|---|---|---|---|---|
| `training.enabled` | `true` | `false` | bool | 启动（`setup.rs:67-202`、`training.rs:35`） | true=教学观察车+三靶车+计分面板；false=默认场景无训练靶（`training::manual_targets` 每帧读，热改会半残） | 必须 true；改 false 等于关题 |
| `training.hit_detection` | `"swept"` | `"swept"` | `swept/shadow/legacy`（`ballistics.rs:28-35`） | 每次发射读取（`systems/projectile.rs:137-141`） | `swept`=权威有限半径扫掠；`shadow`=只记录影子副本；`legacy`=旧碰撞 | ❌ 禁止改（改判定语义=改题）；保持 swept |
| `training.hit_debug` | `false` | `false` | bool | 每帧（`ballistics.rs:780,826,855,879`） | 画装甲网格/扫掠/弹着 gizmo，降 FPS | 仅调试；保持 false |
| `training.damage_per_hit` | `10.0` | `10.0` | f64>0（非法回退 10，`score_model.rs:32`） | **启动**（`scoreboard.rs:23` 用 `SimulationConfig::default()` 建 Board） | 直接乘 DPS：改它=改分 | ❌ 绝对禁止 |
| `training.observer` | `[-11.0,0.01,0.0]` | `[-11.0,0.01,0.0]` | 米，无校验 | 启动（`training.rs:41-46`） | 观察车位姿，决定距离/视角 | ❌ 固定；改距离只用 `targets_x` |
| `training.targets_x` | `-8.0`（=3.0 m） | `-5.0`（=6.0 m） | f32；须在观察位前方（约 > -10.5 才有意义），受地台/近裁剪限制 | **仅 spawn**（`training.rs:49-57`；训练地台 `setup.rs:79-94`） | 靶车中心 x；名义距离 = targets_x+11；热改无效（必须新会话） | ✅ 正式验收允许按档覆盖（3/4.5/6 m），记录进 provenance |
| `training.targets_y` | `0.0` | `0.0` | f32，米 | 仅 spawn | 靶车高度：抬高会改俯仰难度和命中面 | 演示可用（垂直偏移实验），正式固定 0 |
| `training.lane_spacing` | `2.0` | `2.0` | f32；断言 `lane_spacing - translation_amplitude > 1.0`（`training.rs:38-40`） | 仅 spawn（中心 z 坐标，`training.rs:50`） | `solo_target=true` 时选中靶被强制放 z=0（`training.rs:23-24`），lane 只决定“其余两台停在哪”；false 时三台分居 z=-2/0/+2 | 正式固定 2（solo=true，lane 实际不影响画面） |
| `training.solo_target` | `true` | `true` | bool | 每 tick（`training.rs:20-26,72-77`；判定查询 `ballistics.rs:619,908`） | true=只保留当前选中靶，其余 y+50 m 停放并隐藏、且从 swept 几何里剔除（避免打到别的车被计 off_target/串槽）；false=三台同时在场 | 保持 true；热改会让命中几何与渲染不同步，禁止窗口内改 |
| `training.translation_amplitude` | `0.5` | `0.5` | f32≥0；与 lane 断言耦合 | 每 fixed tick（`training.rs:29`；弹道加速界 `ballistics.rs:711-714`） | 平移靶 z 正弦幅值（米）；正式平移项用 0.5 | 正式固定 0.5；演示可调（须重开会话） |
| `training.translation_period` | `4.0` | `4.0` | f32>0（断言 `training.rs:38`） | 同上 | 周期（秒）；峰值速度 A·2π/T = 0.785 m/s（T=4），正式平移项覆盖成 π（峰值 1.0 m/s，`run_assessment.sh:30-31`） | 正式口径以覆盖值为准（注意与 config 默认不同！）；演示可调 |
| `training.rotation_speed` | `2.0` | `2.0` | f32，rad/s；无校验 | 每 fixed tick（`training.rs:28`） | 旋转靶 yaw 角速度；4 块板 90° → 换板周期 = (π/2)/ω = 0.785 s @ω=2（`docs/part2a_optimization_report.md:39` 记录“每 ~0.8 s 换板”） | 正式固定 2.0；演示可调（1.0 更慢/3.0 更难） |

### 2.3 物理/弹道/平台（这些不是“环境”，动了就是改题）

| 键 | 当前值 | 说明 | 生效时机 | 安全性 |
|---|---|---|---|---|
| `physics.fixed_hz` | `120.0` | 固定物理步频；`max(1.0)`（`main.rs:130-132`） | **显式热重载**（`config.rs:437-442`） | ❌ 禁止改：改变 swept 判定与物理确定性 |
| `physics.substep_count` | `8` | 120 Hz × 8 = 960 Hz 子步（`config.toml:74-76`） | 显式热重载 | ❌ 禁止改 |
| `vehicle.*` | rotation 7.42 / gimbal 2.5 / deadband 0.05° / pitch 0.785 / max 6.0 / accel 6.0 / exp 2.5 | 底盘/云台速度模型；`gimbal_rotation_speed` 在 ROS 回调里每帧读（`ros2/plugin.rs:459`），`max_speed` 等 spawn 时用（`setup.rs:325-331`） | 混合 | ❌ 禁止改：改云台限速/加速度=换执行机构 |
| `projectile.*` | lifetime 5 / speed 25 / cooldown 0.05 / diameter 0.017 / mass 0.0032 / friction 1.1 / damping 0 / aero **false** / wind 0 / uav 5.0,0.5 | 弹道与射速；speed 每发读并作为 `bullet_speed` 发布给训练器（`ros2/plugin.rs:262`），cooldown 在启动时建 Timer（`main.rs:268-271`），aerodynamics 每 fixed tick | 混合 | ❌ 禁止改：改射速/弹速=改 DPS 上限与弹道题面 |

### 2.4 训练进程环境变量（一次训练进程内有效；改值需重启训练进程，bench 天然每次新起）

| 变量 | 作用 | 读取时机 | 备注/安全 |
|---|---|---|---|
| `RM_DETECTOR` | `opencv/hybrid/pose` 检测后端 | 启动（`src/main.cpp:214`、`src/realtime_processor.cpp:14-16`） | bench 用 `--detector` 设置 |
| `RM_TRACKING_CONFIG` | 跟踪 YAML 路径 | 启动（`src/realtime_processor.cpp:12`） | bench 用 `--tracking` 设置 |
| `RM_IMAGE_DUMP / RM_IMAGE_EVERY / RM_IMAGE_QUALITY` | 落盘检测器输入帧（JPEG） | 启动（`src/main.cpp:125-139`） | `--images` 自动设置；后台线程有界队列，满则丢旧帧（`:151-163`），只做抽样证据，不可当全帧计数 |
| `RM_DETECTION_LOG / RM_TIMING_LOG / RM_AIM_LOG / RM_IO_LOG` | 逐帧/逐发 JSONL | 启动（`src/main.cpp:220-227`、`src/realtime_processor.cpp:69`） | bench 自动写入 out/ |
| `RM_POSE_SOCKET / RM_POSE_MODEL` | hybrid/pose 的 CUDA worker socket / ONNX 路径 | 启动（`src/pose_inference.cpp:99-106`） | `--detector hybrid/pose` 时 bench 自动起 `scripts/pose_gpu_server.py` |
| `RM_POSE_CONF` | pose 网络置信度阈值（默认 0.25，`lessons/lesson03_detection.cpp:357-363`） | 首次调用静态初始化 | 影响检出，属于“检测器参数”，**不是环境**；A/B 时用 `--env` 并记录 |
| `RM_HYBRID_MIN_CONF / RM_HYBRID_MIN_MARGIN / RM_HYBRID_INFERENCE_BUDGET` | hybrid 分类门限/每帧网络预算（默认 0.55 / 0.10 / 3，`lessons/lesson03_detection.cpp:546-579`） | 首次调用静态初始化 | 同上 |
| `RM_HYBRID_CLAHE / RM_HYBRID_CLAHE_CLIP` | hybrid 裁剪图低照度增强（默认关，`:485-501`） | 每次分类裁剪时读 | **低照度演示的可选“增强开关”**，默认必须关（否则与基线不可比） |
| `RM_LIGHTBAR_THRESHOLD` | 传统灯条 B-R 阈值（默认 70，`lessons/lesson03_detection.cpp:313-317`） | 首次调用静态初始化 | 检测器参数，不是环境 |
| `RM_FAR_RECOVERY / RM_FAR_RECOVERY_FRAMES` | 远距低阈值兜底开关/连续空帧数（默认开 / 12，`:339-352`） | 首次调用静态初始化 | 6 m 检出依赖它（见 §3） |
| `RM_LIGHTBAR_SUBPIXEL / RM_SPLIT_MERGED / RM_ARMOR_SIZE_POLICY / RM_ARMOR_RATIO_MAX` | 灯条亚像素/粘连再分割/板型策略 | 首次调用静态初始化 | 检测层 A/B 开关（`configs/simulation.yaml:16-26` 有注释）；不是环境 |
| `RM_HYBRID_LOG` | hybrid 候选日志 | 首次调用静态初始化 | 诊断 |
| `RM_TARGET_FILTER` | 目标滤波开关 | 首次调用静态初始化（`src/lesson04_runtime.cpp:841`） | 算法参数 |
| `RM_PREVIEW_FPS` | 训练预览窗口刷新率（10–120，默认 60，`src/main.cpp:217-219`） | 启动 | 不影响采集/发布 |
| `RM_BALLISTIC_DRAG / RM_BULLET_CD / RM_BULLET_MASS_KG / RM_BULLET_DIAMETER_M` | 训练侧弹道模型覆盖 | 启动（`lessons/lesson05_aiming.cpp:212-226`） | ❌ 换弹道=改题；默认不设 |
| `TRAINING_HIT_LOG` | 命中日志路径（bench 设置，`bench.py:410`） | 启动 | 证据 |

### 2.5 仿真器进程环境变量

| 变量 | 作用 | 读取时机 | 备注 |
|---|---|---|---|
| `BEVY_ASSET_ROOT` | 资产目录（必须指到 `simulation/simulator`） | 启动 | bench 自动设（`bench.py:401`）；手工起必须设 |
| `ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY / FASTRTPS_DEFAULT_PROFILES_FILE` | DDS 域/配置 | 启动 | bench 默认 `137`/localhost（`bench.py:399-400`），手工脚本 `run_simulator.sh` 用 `89` → **混用会收不到图** |
| `LD_LIBRARY_PATH / RUST_LOG / MALLOC_ARENA_MAX / WINIT_UNIX_BACKEND（unset Wayland）` | 运行环境 | 启动 | bench 已设；`RUST_LOG=warn` 时训练侧 `TRAINING_TARGET` 日志仍会打（`training.rs:78`） |
| `TRAINING_PANEL_SCREENSHOT` | 模拟器启动 5 s 后把主窗口存到该路径（一次性） | 运行到 5 s 时（`scoreboard.rs:132-139`） | 面板证据的**备选**通道；bench 默认用 X11 截图，不依赖它 |
| `DAEDALUS_FORCE_TALOS_CAPTURE` | 强制 talos 采集（需 talos 特性） | 启动（`main.rs:134-148`） | 当前 bench 用 ROS2 构建，不需要 |
| `DAEDALUS_AUDIT_MAX_FRAMES` | `--audit-capture-out` 帧数上限 | 启动 | 数据集/真值通道（`docs/round19_dataset_capture.md:6-35`），不是考核通道 |

---

## 3. 靶距换算与可测范围

### 3.1 公式

- 观察车位姿固定：`observer=(-11.0, 0.01, 0.0)`，yaw=-90°（朝 +X，`training.rs:41-46`）。
- 选中靶（`solo_target=true`）中心：`(targets_x, targets_y, 0.0)`（`training.rs:19-24,50`）。
- **名义距离** `d = targets_x - (-11.0) = targets_x + 11.0`（米，观察位→靶车中心；历史口径见 `docs/dual_line_assessment.md:26`）。
- 相机光心在车体前方约 0.1–0.2 m，且装甲前板在靶车 root 前方约 0.2 m → **相机→前装甲板 CENTER 实测比名义距离短约 0.35 m**（3 m 档实测 2.65 m，`docs/lesson04_acceptance_report.md:50`；其它档未逐档实测，按同偏移估算）。
- 像素尺度：`fx=1303.6753236814714`（`configs/simulation.yaml:29-31`），小装甲板宽 0.135 m、虚拟灯条竖直长 0.0596 m（`configs/lesson05_tracking.yaml` 的 `models.small.points_m` y 范围 ±0.0298；板尺寸见 `docs/part2b_optimization_report.md:33`）。像素宽 `p = fx·W/d`；hybrid/pose 网络输入为 640×640 letterbox（`lessons/lesson03_detection.cpp:356-374`，1440×1080 → 缩放 0.444、上下留 114 灰边）。

| `targets_x` | 名义 d | 相机→前板（估） | 装甲板宽 px@1440 | 640 输入里 px | 灯条竖长 px@1440 | 检出经验（仓库实测） |
|---:|---:|---:|---:|---:|---:|---|
| -8.0 | **3.0 m** | ~2.65 m | ~59 | ~26 | ~26 | 稳定：近静止 100%、DPS 88–92；连续 50 s 稳定锁定（`config.toml:120-123`、`docs/round13_optimization_report.md:251`） |
| -7.0 | 4.0 m | ~3.65 m | ~44 | ~20 | ~19 | 4 m 恢复 100% 检出但跟踪会 TEMP_LOST（`config.toml:122-123`） |
| **-6.5** | **4.5 m** | ~4.15 m | ~39 | ~17 | ~17 | 正式平移/旋转档；4.5 m 小板 PnP 距离噪声 ±0.35 m（`docs/round13_optimization_report.md:73`、`docs/lightbar_subpixel.md:16,156`） |
| **-5.0** | **6.0 m** | ~5.65 m | ~29 | ~13 | ~13 | 远静止档：严格阈值必丢检，靠 12 帧低阈值兜底；opencv 90.5/94.6%，hybrid 67–85%，can_fire 57–75%（`docs/part2a_optimization_report.md:18`、`docs/part2b_optimization_report.md:19,51-52`） |
| -3.5 | 7.5 m | ~7.15 m | ~23 | ~10 | ~10 | 无实测；预期检测/解算很不稳定（灯条 10 px 级） |
| -3.0 | 8.0 m | ~7.65 m | ~22 | ~10 | ~10 | **名义上限**（若 8 m 门限生效即被丢弃）；实际已超出可靠检测，只做负向演示 |
| -2.0 | 9.0 m | — | — | — | — | 超出 8 m 文档上限；不建议 |

> 表中像素为按 fx 与几何的**计算值**，与仓库实测“6 m 装甲 ~30 px”“6 m 灯条 9–13 px、1 px 宽”“4.5 m 板宽 ~40 px”吻合（`config.toml:121`、`lessons/lesson03_detection.cpp:328-331`、`docs/round13_optimization_report.md:140`）。

### 3.2 8 m 门限的真实状态（必须在报告里写清楚）

- 代码注释声称“超过 8 m 当作无观测丢弃”（`include/tracking_state.hpp:144-148`），YAML 也写了 `max_target_range_m: 8.0`（`configs/lesson05_tracking.yaml:9`）。
- 但在当前 HEAD 上 `load_tracking_state()`（`src/lesson04_runtime.cpp:290-409`）**没有读取该字段**，全仓库也没有任何使用点（`git grep max_target_range` 只命中声明与 YAML）。因此：**8 m 是文档性/历史性上限，不是运行时硬门限**；可测距离由检测（≲6 m）与 PnP/几何决定。若验收报告引用“自瞄上限 8 m”，应注明“配置声明 8 m，当前二进制未接线”，否则与代码事实不符。
- 若现场版本确实接线（未来改动），则 `targets_x > -3.0` 的观测会被丢弃，演示距离上限就是 8 m 名义距离。

### 3.3 推荐演示距离

| 档位 | 命令键 | 名义/相机→板 | 用途 | 风险 |
|---|---|---|---|---|
| 近 | `--sim-set training.targets_x=-8.0` | 3.0 / ~2.65 m | 正式近静止项、环境矩阵基准（检测余量最大） | 已到射频上限，环境差异在 DPS 上可能看不出来（见 §6.1） |
| 中 | `--sim-set training.targets_x=-6.5` | 4.5 / ~4.15 m | 正式平移/旋转项、演示“检测开始吃力” | 距离噪声放大俯仰抖动，旋转项有 QF 上限 |
| 远 | `--sim-set training.targets_x=-5.0` | 6.0 / ~5.65 m | 正式远静止项、演示低照度/噪声退化 | 检测靠兜底、6 m 检出率与 can_fire 明显下降；单轮方差大 |
| 负向 | `--sim-set training.targets_x=-3.0` | 8.0 / ~7.65 m | 演示“超出检测包线”：预期空检/丢跟踪 | 不得用于计分；需 observe-only 并说明 |

合法范围与约束：`targets_x > observer.x`（≈ -10.5 以上才可能进画面）；训练地台宽 3.2 m 跟着 `targets_x` 移动（`setup.rs:79-94`），所以大幅改 x 时地台仍托得住靶车；`lane_spacing - translation_amplitude > 1.0` 是启动断言（`training.rs:38-40`），默认 2.0-0.5=1.5 通过，若要放大平移幅值必须同时放大 lane（但 solo=true 时 lane 不可见，只影响断言）。

补充：水平 FOV ≈ 57.8°（fov_y=45°、aspect 1440/1080，`capture.rs:148-167`），半角 28.9°。`solo_target=false` 时 ±2 m 车道在 3 m 处张角 33.7°，**出画面**；4.5 m 处 24.0° 才可见——这是“3 m 档必须 solo、否则只能看到中间一台”的几何原因。

---

## 4. 三种运动状态：实现、F6 槽位、面板与 bench scenes 的对应

运动实现集中在 `simulation/simulator/src/training.rs`（权威位姿函数 `pose_at`，渲染与 swept 命中查询共用同一函数）：

- `kind=0`：静止；`kind=1`：`p.z = A·sin(2πt/T)` 横向正弦（`training.rs:29`）；`kind=2`：`yaw = π/2 + ω·t`（`training.rs:28`），4 块板 90° 分布（`robomaster/common.rs:35-45` 的 `armor_count=4`）。
- 所有靶车在训练模式下被设为 `RigidBody::Kinematic`（观察车 ROTATION_LOCKED），`move_targets` 每 fixed tick 直接写 position/rotation 并清零速度（`setup.rs:344-347`、`training.rs:60-81`）——命中判定使用解析运动而非物理仿真，改运动参数会同时改“看到的目标”和“可命中几何”。
- 摆放：`center=(targets_x, targets_y, (kind-1)·lane_spacing)`（`training.rs:50`）；`solo_target=true` 时未选中靶被抬到 `targets_y+50 m` 并隐藏、且从 swept 几何剔除（`training.rs:11,20-26,72-77`、`ballistics.rs:619`）。

| bench `--scenes` | `SCENE_KEYS`（`bench.py:45-46`） | 板/槽位 | 靶车实体名（`training.rs:47-48`） | 车辆/装甲标签 | 计分面板名字（`scoreboard.rs:42,90`） | 运动参数 | 备注 |
|---|---|---|---|---|---|---|---|
| `static` | 0 | 槽 0 | `STATIC_3` | 3 号步兵（`INFANTRY_THREE_CONFIG`，B3 标签，小板） | 按钮“静止 3”/当前“静止靶 3” | 无（yaw 固定 π/2） | 正式近/远静止项 |
| `translation` | 1 | 槽 1 | `TRANSLATING_4` | 4 号步兵（`INFANTRY_FOUR_CONFIG`，B4） | 按钮“平移 4”/当前“平移靶 4” | z 正弦，默认 A=0.5 m、T=4 s（峰值 0.785 m/s）；正式项覆盖 T=π（峰值 1.0 m/s） | 正式中距平移项 |
| `rotation` | 2 | 槽 2 | `ROTATING_2` | 2 号（`SENTINEL_ROBOT_TWO_CONFIG`，`InfantryTwo` 标签，B2） | 按钮“旋转 2”/当前“旋转靶 2” | yaw=π/2+2.0·t；换板周期 (π/2)/ω=0.785 s | 正式中距旋转项 |

面板与按键约定（`scoreboard.rs:31-60,64-87`、`score_model.rs:34-60`）：

- 面板标题“三靶测试 · 装甲板命中”，按钮行：静止 3 / 平移 4 / 旋转 2 / 开始暂停 / 清零全部 / 导出 JSON；提示行写明“F6 选靶 F7 开始/暂停 F8 清零 F9 导出｜命中率=本靶命中/本轮发射；误中其他车不计伤害”。
- `F6` = 选中槽 `(selected+1)%3`，**只在暂停时允许**（`score_model.rs:37-39`）；`F7` 开始/暂停（计秒只在 running 且当前槽累加，`score_model.rs:34-36`）；`F8` 清零并 `epoch+1`（在途弹按 epoch 拒收，`score_model.rs:40-44`）；`F9` 把 `training_scores.json` 写到模拟器 cwd（即 `<out>/`，`scoreboard.rs:77-84`），字段 `{damage_per_hit, targets:[{target,shots,hits,off_target,damage,test_seconds,accuracy_percent,dps}]}`。
- 计分语义：单发命中自己槽位的装甲 +10；命中别的装甲计 `off_target`；车身/地面命中算 miss（`score_model.rs:45-60`）。`solo_target=true` 时另外两台已停放+隐藏，正常不会串槽，bench 还会校验其它槽 `test_seconds==0`（`bench.py:645-649`）。

与 bench.py 的关系：

- `--scenes` 是逗号列表，只能是 `static,translation,rotation`（`bench.py:337-340`）；对每个 scene 计算 `(target - current_scene) % 3` 次 F6（`bench.py:552-559`），随后 `--attempts` 次 `F8→F7→…→F7→F9`（`bench.py:577-660`），每次 attempt 记录 `score_slot=target`（`bench.py:561`）并取 `payload["targets"][target]`（`:644`）。**同一会话内换场景不需要重启模拟器/训练进程**，只需暂停换靶；换距离/换环境才需要新会话（`docs/dual_line_assessment.md:26` 的实测口径：距离切换用不同会话，场景切换同会话完成）。
- `--record` 录的是 X11 窗口 `daedalus`（20 fps H.264，`experiments/record_x11.py:11,23`），包含面板文字与预览画面；**不是 60 fps**，不能用于帧级计时。
- 面板截图：**bench.py 没有 `--panel` 参数**。每个 attempt 自动用 GStreamer `ximagesrc` 抓 `<stem>_panel.png`（`bench.py:150-181,448-460,658-660`），默认开启，`--no-screenshot` 关闭；`F9` 导出 `<stem>_scores.json`。若 X11 截图失败只记 failure、不影响分数（`:456-460`），此时分数仍可由 `hits.jsonl` 离线复算（`:615-623` 注释）。

---

## 5. “不同环境”演示矩阵

### 5.1 环境定义（E0–E4）

| 代号 | 环境 | `--sim-set` 覆盖（除距离外） | 预期图像变化 | 仓库实测/预期 | 风险 | 允许用途 |
|---|---|---|---|---|---|---|
| **E0** | 正常（仓库默认） | 无（只覆盖距离/运动） | — | 近静止 opencv 90.40/90.89 DPS、hybrid 90.40/90.40（`docs/dual_line_assessment.md:21-24`） | 无 | ✅ 正式验收 |
| **E1** | 低照度 | `render.illuminance=100.0`、`render.shadows=false` | 全图变暗：灰度中位数 35.79→30.22（6 组实测，`render/summary.json`） | 3 m 静止检出 opencv 368/368、hybrid 375/375 → **单独低照度在近距看不出退化**（`docs/dual_line_assessment.md:67-71`）；要显差异需叠加 4.5–6 m 或噪声 | 若把“低照度不退化”写成性能结论，需给帧数证据；远距+低照度会放大丢检 | 演示（非正式） |
| **E2** | 投影阴影 | `render.shadows=true` | 地面/车体投影；全图平均亮度无显著变化（35.75 vs 35.79） | 3 m 静止检出 opencv 411/411、hybrid 379/379（同上）→ 阴影单独也不影响这组取景；阴影边缘可能给传统差分制造假灯条 | 阴影+旋转/跨板伪配对风险未实测 | 演示（非正式） |
| **E3** | 镜头辉光 | `vision.bloom_intensity=0.5`（建议 0.3–1.0 演示档，>1.5 预期过曝） | 采集相机后处理辉光：灯条外扩/相邻灯条粘连；预览/录屏/发布图均可见 | **仓库无闭环数字**；已知同向现象：>55° 内侧灯条被辉光粘成一块（`configs/simulation.yaml:24-26`） | 预期旋转靶换板/伪配对恶化；必须在 `--images` 里留帧证据，结论只写“定性” | 演示（非正式） |
| **E4** | 高噪声 | `vision.noise_sigma=6.0`（基线 2.0，压力档 5–8） | **只在发布帧**加高斯噪声（预览/录屏看不到，`ros2/capture.rs:61-86`） | 仓库无闭环数字；离线噪声实验用过 1.6–3.5 DN（`docs/lightbar_subpixel.md:109-132`）；现有 PnP 距离噪声已 ±0.35 m@4.5 m | 录制/截图无法作证 → 必须 `--observe-only --images`；过高会压 can_fire | 演示（非正式） |

> 选型建议（满足“≥3 种环境”）：E0 + E1 + E2 + E4（有实测/机制最稳），E3 作为可选“辉光压力”演示；若时间只够两种压力环境，选 **E1 低照度 + E4 高噪声**（前者影响传统阈值链路，后者影响角点/PnP 链路，且分别对应两条策略的失败模式）。**所有 E1–E4 结果不得混入正式验收表**。

### 5.2 演示矩阵建议（两策略 × 场景 × 环境）

| 组 | 目的 | 会话数（每策略） | 配置 | 时长/attempts |
|---|---|---|---|---|
| G1 正式四件套（E0） | 最终验收分数 | 3（near / far / motion） | `run_assessment.sh:28-32` 口径：near -8.0、far -5.0、motion -6.5 + A=0.5/T=π/ω=2 | 20 s × 2 × 3 场景 |
| G2 距离一致性（E0） | 展示“近/中/远”差异 | 3（3.0 / 4.5 / 6.0，static） | near/mid/far 三档 `targets_x` | 20 s × 2 |
| G3 环境压力（E1/E2/E3/E4） | 展示视觉链路鲁棒性 | 4（environments，near static） | 见 §5.1 覆盖 + `targets_x=-8.0` | 观察型 10 s × 1（`--observe-only`，配 `--images`） |
| G4 环境压力-计分冒烟（可选） | 证明“环境变了分数会变” | 2（lowlight / noise，near static） | E1、E4 + 正式计分 | 20 s × 2，标注非正式 |
| G5 负向（可选） | 展示包线外失效 | 1（8 m 名义，`targets_x=-3.0`，observe-only） | E0 + 8 m | 10 s × 1 |

两条策略（opencv / hybrid）各自跑一遍；hybrid 需要 CUDA worker + 权重（bench 默认权重 `/home/minsu/RM/week3/week3_submission/03_improved_pose/weights/best.pt`，`bench.py:43,525-538`），启动慢、GPU 占用高，**不要与正在进行的正式计时会话并行**。

### 5.3 可直接执行的命令模板

统一入口：`bash experiments/run.sh …`（该脚本 source ROS2 与接口环境后 exec bench.py，`experiments/run.sh:1-10`）。输出目录必须**不存在**（`bench.py:342`）。`--lock` 用全局 flock `/tmp/rm_closedloop.lock`（`bench.py:327-332`），与现场正在跑的验收会话自动串行。

**(1) 正式口径单场景（E0，含录屏 + 面板截图 + GT）**

```bash
bash experiments/run.sh --out /tmp/env_matrix/E0_opencv_near --detector opencv --tracking configs/lesson05_tracking.yaml --binary build/training --sim-yaml configs/simulation.yaml --sim simulation/simulator/target/release/daedalus --scenes static --seconds 20 --attempts 2 --attempt-retries 0 --lock --record --sim-set training.targets_x=-8.0
```
（`--gt` 默认开启：gt_logger 被动写 `out/gt.jsonl`，`bench.py:539-542`；面板 `<stem>_panel.png` 默认自动抓，`--no-screenshot` 才关。）

**(2) 环境观察型（E1 低照度；E2/E3/E4 只换最后几行覆盖）**

```bash
bash experiments/run.sh --out /tmp/env_matrix/E1_lowlight_opencv --detector opencv --tracking configs/lesson05_tracking.yaml --binary build/training --sim-yaml configs/simulation.yaml --sim simulation/simulator/target/release/daedalus --scenes static --seconds 10 --attempts 1 --attempt-retries 0 --observe-only --no-gt --images --image-every 15 --lock --record --sim-set training.targets_x=-8.0 --sim-set render.illuminance=100.0 --sim-set render.shadows=false
# E2 阴影：   --sim-set render.shadows=true
# E3 辉光：   --sim-set vision.bloom_intensity=0.5
# E4 高噪声： --sim-set vision.noise_sigma=6.0
```
观察型：allow_fire 被强制 false（`bench.py:359-366`），面板 0 发射；检测证据看 `detections.jsonl` + `images/`。

**(3) 环境压力-计分冒烟（可选，结果必须标注“非正式”）**

```bash
for env in lowlight shadows bloom noise; do
  case "$env" in
    lowlight) EXTRA="--sim-set render.illuminance=100.0" ;;
    shadows)  EXTRA="--sim-set render.shadows=true" ;;
    bloom)    EXTRA="--sim-set vision.bloom_intensity=0.5" ;;
    noise)    EXTRA="--sim-set vision.noise_sigma=6.0" ;;
  esac
  bash experiments/run.sh --out "/tmp/env_matrix/smoke_$env" --detector opencv --tracking configs/lesson05_tracking.yaml --binary build/training --sim-yaml configs/simulation.yaml --sim simulation/simulator/target/release/daedalus --scenes static --seconds 20 --attempts 2 --attempt-retries 0 --lock --record --sim-set training.targets_x=-8.0 $EXTRA
done
```

**(4) 中距运动（4.5 m，正式平移/旋转口径）**

```bash
bash experiments/run.sh --out /tmp/env_matrix/E0_opencv_motion --detector opencv --tracking configs/lesson05_tracking.yaml --binary build/training --sim-yaml configs/simulation.yaml --sim simulation/simulator/target/release/daedalus --scenes translation,rotation --seconds 20 --attempts 2 --attempt-retries 0 --lock --record --sim-set training.targets_x=-6.5 --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265 --sim-set training.rotation_speed=2.0
```

**(5) 远距 6 m（正式远静止口径）**

```bash
bash experiments/run.sh --out /tmp/env_matrix/E0_opencv_far --detector opencv --tracking configs/lesson05_tracking.yaml --binary build/training --sim-yaml configs/simulation.yaml --sim simulation/simulator/target/release/daedalus --scenes static --seconds 20 --attempts 2 --attempt-retries 0 --lock --record --sim-set training.targets_x=-5.0
```

**(6) hybrid 线**：把 `--detector opencv` 换成 `--detector hybrid`（bench 会自动起 CUDA worker 并校验权重哈希，`bench.py:525-538`）；其余参数不变。若本机 CUDA/权重环境不确定，hybrid 只作为答辩演示，正式分用 opencv（`docs/part2b_optimization_report.md:25-28`）。

**(7) 手工（非 bench）调环境**：不建议用于证据。如确需，把 `simulation/simulator/config.toml` 拷到临时目录、修改后在该目录启动模拟器（`SimulationConfig::load()` 读 cwd 的 `config.toml`，`config.rs:318-323`），并保持与训练进程同 `ROS_DOMAIN_ID`（手工脚本默认 89，bench 默认 137），否则训练器收不到图像。

### 5.4 执行纪律（写进验收流程）

1. **一次只跑一个会话**，永远带 `--lock`；现场正在跑的验收会话会占锁，等待时间记在 `run_summary.json.lock_wait_seconds`（`bench.py:748-752`）。
2. 环境演示与正式计时**分开时段**跑；环境项（E1–E4）一律标注“非正式”，只用于展示鲁棒性/失败模式。
3. 每个会话结束核对：`run_summary.json.ok`、`scores_*/accuracy/dps`、`other_slots_clean`、`training_restarts=0`、`failures=[]`、`provenance.json.sim_overrides` 与预期完全一致（多一个/少一个覆盖都作废）。
4. 重新跑同一条件必须换新 `<out>` 目录（bench 拒绝已存在目录），便于逐会话对比方差。
5. `--record` 只做演示视频；面板证据用自动 PNG + `F9` JSON；检测证据用 `detections.jsonl` + `images/`（E3/E4 必须，因为辉光/噪声在录屏里不同步可见）。

---

## 6. 已知限制（引用证据）

### 6.1 60 fps 渲染 vs 10 Hz 射频量化

- 渲染/图像发布节奏由 `window.max_fps=60`（`config.toml:6-7`）+ `pace_application_frames`（`main.rs:41-55`；0 表示不限帧）钳制；历史处理 FPS 59.3–59.9（`docs/DSH_HANDOFF_自瞄项目优化.md:21`）。
- 开火在 ROS2 回调里被 `AverageRateLimiter::from_hz(10.0)`（`ros2/plugin.rs:412-419,564`；实现见 `ros2/prelude.rs:19-24`，注释专门提醒“f32 会把名义 10 Hz 变成 8 Hz”）+ `projectile.cooldown=0.05` 双重限制。单发 10 伤害 → **DPS 上限 100**（`docs/part2b_optimization_report.md:32-35`）。
- 实测开火间隔被 60 fps 帧栅格与 100 ms 门量化：104 个 116.7 ms 间隔里 97 个已在死区窗口内（`docs/round20_research_synthesis.md:81-82`）；近静止 DPS 90–92 已是上限的 90–92%（`docs/round13_optimization_report.md:22,278`）。结论：**近距静止项上，任何只改检测/环境、不改射速的方案都很难在 DPS 上产生 >5% 的可分辨变化**；应改用命中率/`can_fire`/检出率，或改 4.5–6 m。

### 6.2 swept 命中判定的 QueryFailure（已于 2026-11-27 修复）

> **2026-11-27 更正**：本节“QF 是环境上限、程序侧不可消除”的结论已被证伪并修复。QF 的真实原因是
> Parry 对旋转装甲返回 `Failed/OutOfIterations` 后被旧代码扩大成整发失败；另发现线性查询浅擦装甲板
> 会静默漏检。修复后真实日志回放 117/117 发恢复，现场旋转 A/B 的 QF 104→0、面板命中率
> 64.74%/67.53%→90.97%/90.91%；计分语义未改。详见
> [simulator_hit_detection_fix.md](simulator_hit_detection_fix.md)。以下旧记录保留用于历史追溯。

- 权威命中 = `ballistics.rs::first_hit` 对运动物体做 `cast_shapes_nonlinear`（`ballistics.rs:366,395-451`）；GJK/距离查询失败、TOI 非有限或越界即整发 `QueryFailure`（`:445-451,718-727,771-773`），只算 miss、不计伤害（`scoreboard.rs:102-129`、`score_model.rs:50-60`）。
- 实测：旋转靶 QF 占发射 29–35%（`docs/round13_optimization_report.md:77-92`、`docs/round20_research_synthesis.md:79-80`）；不同会话 24–35%（`docs/round13_optimization_report.md:246`）；某些配置/会话到 40–50%（`docs/part2a_optimization_report.md:112,169`）。这意味着**旋转项面板命中率上限约 65–71%**；把它当“算法退化”会误判，必须按“可转化上界”单列（同 docs 做法）。改 `hit_detection`/物理来消除 QF = 违规。

### 6.3 会话方差

- 旋转靶同二进制同配置单轮 20 s DPS 16.9–25.3，4 attempts 均值可差几 DPS（`docs/part2a_optimization_report.md:96,112,174`）；平移 session 间 4–7 pp（`:15`）；远静止跨会话 67–85（`docs/part2b_optimization_report.md:19`）、`docs/course_acceptance_checklist.md:30-31` 把远静止波动 14–17 直接列为未解决项。
- 因此：正式规则“每项两次取高”（`docs/dual_line_assessment.md:13,19-24`），对比必须同二进制、同 YAML、同环境、至少 2 attempts；**环境演示与基线交替跑容易把 QF 抽签误读成环境效应**，建议同一环境至少 2 attempts，并同时导出 `hits.jsonl` 做 QF 归因。

### 6.4 其他需要写进报告的限制

- `vision.noise_sigma` 只作用于发布路径（`ros2/capture.rs:61-86`）：**录屏/面板截图不自证噪声**，需 `--images`/`--audit-capture-out` 留帧；`vision.bloom_intensity` 只挂在采集相机（`capture.rs:65-72`），ROS2 构建下预览可见、非 ROS2 构建无效果。
- 采集分辨率/`camera.fov` 与训练侧 YAML 内参（fx=1303.675/cx=720/cy=540，`configs/simulation.yaml:29-31`）强耦合；改分辨率不会自动改内参（`src/main.cpp:246-256` 只打印警告），PnP 距离会成比例错 → 任何“改分辨率看检出”的演示都不具备计量意义。
- `--images` 是后台有界队列抽样（最多 8 帧缓冲，满了丢旧帧，`src/main.cpp:151-163`），不能按 dump 帧数算检出率；检出率要用 `detections.jsonl`（全帧）。
- `--record` 是 20 fps X11 抓屏（`record_x11.py:11,23`），不是渲染帧率，不能用于计时/丢帧统计。
- 模拟器关闭时偶发 SIGABRT，属已知 Daedalus 关闭行为；分数在导出之后，不受影响（`bench.py:741-743`、`docs/dual_line_assessment.md:26`）。
- 手工脚本 `run_simulator.sh`/`run_training.sh` 用 `ROS_DOMAIN_ID=89`，bench 用 `137`（`bench.py:399`）——混用两侧会“没有图像”，手工演示前先对齐域。
- 面板/录屏截图需要窗口焦点与 X11（bench 用 `focus()` 保证，`bench.py:60-81`）；现场正在跑的会话占用焦点时不要并行操作键盘注入。
- 仓库内 E1/E2 有实测数字（3 m 静止检出帧数、灰度中位数），**E3 辉光 / E4 高噪声没有闭环实测**——报告里只能写“机制预期 + 本次演示观察”，不得写成性能结论。

---

## 7. 证据索引（关键 file:line）

| 主题 | 证据 |
|---|---|
| 配置结构与默认值 | `simulation/simulator/src/config.rs:8-35,84-126,150-175,240-290,318-371,453-486`；`simulation/simulator/config.toml:3-132` |
| 热重载只应用 physics | `config.rs:373-451`（尤其 437-442） |
| 照度/阴影/主相机 FXAA | `setup.rs:38-47,229-231` |
| 采集相机 + Bloom | `capture.rs:27-73` |
| 噪声施加（发布路径） | `ros2/capture.rs:61-86`；`vision_fidelity.rs:66-144`；`ros2/plugin.rs:568-586` |
| 自发光 boost | `vision_fidelity.rs:31-64`；`main.rs:343-347` |
| 采集分辨率/深度/livox | `ros2/plugin.rs:546-557,596-614` |
| 训练场景/三靶/运动 | `training.rs:11-81`；`setup.rs:67-94,166-202,344-347,361-367` |
| 靶车配置与装甲标签 | `robomaster/common.rs:31-45` |
| 计分面板/按键/导出 | `scoreboard.rs:31-100`；`score_model.rs:29-60` |
| 计分物理/命中/QueryFailure | `ballistics.rs:28-35,61-69,366,395-451,711-727,771-773,790-808` |
| 射频 10 Hz | `ros2/plugin.rs:400-419,564`；`ros2/prelude.rs:19-24` |
| `--sim-set`/provenance/env | `experiments/bench.py:183-205,286-346,351-416` |
| 会话启动与 F6/F7/F8/F9/录屏/截图 | `experiments/bench.py:426-435,516-660,715-809` |
| 三种运动与 bench scenes 映射 | `experiments/bench.py:45-46,552-561,644-649` |
| 正式四件套口径 | `experiments/run_assessment.sh:15-32`；`experiments/round11_matrix.py:10-19` |
| 距离口径/实测分数 | `docs/dual_line_assessment.md:19-28,63-73`；`docs/lesson04_acceptance_report.md:48-50` |
| 6 m/4.5 m 检出经验 | `config.toml:120-123`；`lessons/lesson03_detection.cpp:309-352,356-374`；`docs/round13_optimization_report.md:73,140`；`docs/part2a_optimization_report.md:18`；`docs/part2b_optimization_report.md:19,51-52` |
| QF/方差/射速上限 | `docs/round13_optimization_report.md:22,77-92,246,251,278`；`docs/round20_research_synthesis.md:79-87`；`docs/part2a_optimization_report.md:96,112,169,174`；`docs/part2b_optimization_report.md:19,32-35` |
| 8 m 门限未接线 | `include/tracking_state.hpp:144-148`（声明）；`configs/lesson05_tracking.yaml:9`；`src/lesson04_runtime.cpp:290-409`（未读取）；`git grep max_target_range` 无运行时使用点 |
| 低照度/阴影实测 | `submission/assessment_20261124_irK8Rd/render/summary.json`（6 条件帧数/灰度/耗时） |
| 环境变量清单 | `lessons/lesson03_detection.cpp:313-352,357-363,477-501,546-579,807`；`lessons/lesson05_aiming.cpp:212-226`；`src/main.cpp:125-139,214-227`；`scoreboard.rs:132-139`；`main.rs:134-148` |
| 数据/真值通道 | `docs/round19_dataset_capture.md:6-43`；`experiments/gt_logger.py:1-52`；`experiments/record_x11.py:1-33` |
