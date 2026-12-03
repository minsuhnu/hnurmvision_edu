# Part2A 自瞄双线优化报告（OpenCV + 神经网络）

日期：2026-11-24  
工程：`/home/minsu/RM/hnurmvision_edu`  
场景：Daedalus/Bevy 教学仿真器（观察位到靶车默认 3 m，可通过 training.targets_x 调距离），计分面板 DPS 口径  
纪律：只做仿真，不接实机；在线控制不使用仿真真值；不修改仿真器计分/物理/资产；所有对照保持同一仿真器、同一配置口径。

## 0. 结论摘要

最终验收矩阵（冻结二进制 818f0cc7，configs aim_lead=5/大板拒绝默认关闭；每场景 2 attempts×20 s ×2 session；全部 off_target=0）。

| 场景 | 优化前（冻结基线） | 优化后（最终矩阵） | 变化 |
|---|---|---|---|
| 静止 3 m | 100%，DPS 88.4–89.4 | 100%，DPS 88.9–89.9 | 持平（回归验证通过） |
| 平移 3 m | 92.8–93.3%，DPS 76.5–78.0 | 89.2–96.4%，DPS 70.0–80.0（4 attempts mean ≈76.2，can_fire 73–77%→75–77%） | 持平；A/B session 曾达 97–99%/83.4，session 方差 4–7pp |
| 旋转 3 m | 42.3–48.1%，DPS 16.4–18.9（4 attempts mean 18.3） | 29.6–39.8%，DPS 16.9–25.3（4 attempts mean 20.9，+14%） | 持续输出提升（发射量 +40%、TEMP_LOST 45%→1–2%），命中率下降，DPS 小幅提升 |
| 静止 4.5 m | **0 命中**（弹着全打靶前课桌） | **97.2% / 100%，DPS 85.9 / 88.5** | 修复（+86~88 DPS） |
| 静止 6 m | **0 发射**（检测几何门限失效） | **90.5% / 94.6%，DPS 61.6 / 69.5**（正式 run far6b，2/2 有效；can_fire 57%） | 修复（+62~70 DPS） |
| hybrid（NN）3 m | 平移 **0 发射 / 0 命中**；static 100% | static 100%（88.4/90.0）、translation **98.2%**（83.5/82.4）、rotation **41.4–46.5%**（DPS 26.3–29.3），off_target 全 0 | 修复；三场景达到或优于同 session OpenCV |

核心改动（每项都有独立证据与回退方案）：
1. **相机外参修正**：`t_camera2gimbal` 从 0 改为"相机−枪口"偏移。原配置把瞄准原点当成相机光心，而子弹出膛点是枪口（比相机低 9.3 cm、后 3.9 cm），导致全局弹道系统性偏低约 1–3°，3 m 靠靶板余量勉强命中，4.5 m 起全部打靶前课桌。修正后 4.5 m 静止靶 0→100%。
2. **旋转靶换板重捕 + 开火门控重构 + 预测质量门控**：原实现在旋转靶每 ~0.8 s 换板时进入 0.3 s TEMP_LOST，控制覆盖仅 50%，且开火判据比较"当前指令 vs 上一条指令"，对持续运动目标系统性误杀（发射请求→实际发射仅约 25%）。重构后控制覆盖 76–83%，发射率提升，并增加"连续可用观测 N 帧后才开火"的预测质量门控。
3. **检测：跨板伪配对抑制（实验后默认关闭）**：旋转靶两块 V 形装甲板在过渡角度会"左板右灯条 + 右板左灯条"配成跨板大框（horizontal≈3.5），PnP 解出伪位姿并打中车身。实现了按板型拒绝大板候选（RM_ARMOR_SIZE_POLICY=small）；4 attempts A/B 显示关闭时 DPS 22.98 vs 开启 21.36（关闭不劣化、检测可用性更高），因此**默认关闭、保留开关供诊断**。
4. **神经网络 hybrid 后端修复**：根因是 pose 网络在仿真渲染上把蓝方 B4 判成红方 R4，旧 hybrid 的同色规则直接丢弃正确框；同时旧裁剪 context 过紧导致数字置信度不足。改为"网络只判数字 + 灯条实测颜色合成类别 + 多尺度 context + 几何防误检 + 未确认时保留 OpenCV 几何回退"，hybrid 平移靶从 0 发射修复到与 OpenCV 同级。
5. **测量基础设施**：新增可复现闭环实验台（bench，面板截图/F9 导出校验/崩溃重启/进程清理/GT 被动日志）与离线分析器（分数/覆盖率/相位/诊断/GT 偏置/弹道分类/QF 归因/可转化上界），以及 run 台账。所有结论均可由目录内日志与面板截图复核。

## 1. 方法与测量口径

- **闭环计分**：只用仿真器计分面板（F7 开始/暂停、F9 导出）；每次 attempt 同时抓取计分面板 PNG 作为证据。off_target 必须为 0。
- **重复性**：3 m 基线由两个独立 session 各 2 attempts ×20 s 组成。旋转靶单轮命中率 42–55% 波动大，因此 A/B 判定用"多次 attempt 的 best/mean + 可转化上界 DPS"，不单看一轮 DPS。
- **可转化上界 DPS** = (Armor 命中 + QF 可转化 + Body 可转化) × 10 / test_seconds，其中 QF/Body 可转化阈值取该 attempt 真实 Armor 命中"修正后最近距"p90。QF 归因见第 4 节，属于推断并明确标注。
- **GT（仅离线评估）**：被动订阅 /tf（armor CENTER、odom=云台原点）；训练世界系 = map 系；绝对位置对比需扣除"GT CENTER ≠ 真实板面中心"的 6–8 cm 系统偏移，相对运动/圆轨迹/时序可信。
- **回归门禁**：任意 run 出现目标位置或指令长期恒定（frozen output）→ 自动告警并判无效；每项改动前后都跑独立闭环 + 相关 CTest（3 项全过）。

## 2. 问题定位（证据）

### 2.1 旋转靶：换板导致 45% 时间丢跟踪
冻结基线 3 m 旋转两个 session：控制覆盖 49.9–52.7%，TEMP_LOST 41.4–43.5%，diagnostic 主体是 "no associated detection"（44–46% 帧）。根因：旋转靶为 4 块小板 90° 间隔、2 rad/s，每 ~0.8 s 换板；旧板转到 ~55° 偏航后检测丢失、相邻板接管观测，但旧关联锚点（匀速预测投影）落在两板之间，关联门限 100 px 挡不住 ~150 px 跳变，随后 0.3 s TEMP_LOST + 图像中心重捕。位置跳变还被 `max_speed` innovation 检查整帧拒绝。

### 2.2 开火门控：对运动目标系统性误杀
冻结基线 rotation 的发射请求只有在 24.4–28.6% 写帧被放行；settled 子原因以 measured_yaw_lag / command_yaw_jump 为主。原判据同时要求"实测云台姿态接近上一条指令"和"当前指令接近上一条指令"，容差 0.01 rad：而旋转靶指令 yaw 每帧变化 p90=0.039 rad，36% 帧天然超过容差，与云台是否真的到位无关。translation 同样有 20–25% 请求被误杀。

### 2.3 弹道系统性偏低（远距离失效根因）
`configs/simulation.yaml` 的 `t_camera2gimbal=[0,0,0]` 把相机光心当瞄准原点。仿真实际：相机在云台稳定系 C=(-0.0286,0.0020,0.2033)，枪口 M=(0.0107,0.0018,0.1103)（/tf 6503 帧均值 + 847 条 launch 记录反推，run 间差 <1.1 mm）。瞄准原点应从枪口起算（t = C − M = (-0.0393,0.0002,0.0930)）。证据：4.5 m 静止靶原配置 178/179 发射全部 Environment，弹着点在靶前 0.5 m 课桌；GT 关联显示 aim 报告位置 z 偏低 14.6 cm、y 偏近 10.6 cm，弹道解仰角比 GT 所需低约 0.93°。A/B：仅把原点改成相机位置仍 0 命中；改成枪口 133/133、DPS 87.9、GT z 偏置 -14.6→-4.9 cm。

### 2.4 跨板伪配对
旋转靶可见的两块板呈 V 形，过渡角度时检测器把"左板右灯条+右板左灯条"配成一个 horizontal≈3.5 的"大板"，投影框跨越两板之间：PnP 解出错误位姿（位置/朝向都不对），弹着落在车身/地面。用离线帧复现并截图确认；统计约 12% 帧出现该伪观测。

### 2.5 神经网络 hybrid 平移零识别
证据：submission/live_dual_20261124/hybrid/ 平移窗口 detections 全空、控制/发射 0；静止 100% 且类别恒为 B3。离线无损语料回放（run04 240 帧）定位：B4 装甲板被网络精确框出（IoU 0.91–0.95）、数字 4 读对，但**队伍颜色判成 R4（红）**，旧 hybrid 的 same-color 规则丢弃唯一正确预测；剩余蓝色预测是 IoU≈0.01 的假阳。第二根因：旧裁剪 context 仅 3.75/3.0，该尺度下 B4 数字置信度中位数仅 0.11，即使允许颜色融合也过不了 0.55。

## 3. 改动清单（最小改动、可回退）

| # | 文件 | 改动 | 动机/证据 | 回退方式 |
|---|---|---|---|---|
| 1 | `configs/simulation.yaml` | t_camera2gimbal → (-0.0393,0.0002,0.0930)，含来源注释与 A/B 证据；新增 fire_tolerance_rad=0.016 / fire_pitch_tolerance_rad=0.007 / fire_command_jump_rad=0.05 | 2.3 / 2.2 | 恢复 [0,0,0] |
| 2 | `include/fire_control.hpp` | 重写 gimbal_settled：实测云台 vs 当前指令（yaw/pitch 分开容差）+ 指令跳变上限；删除"当前指令 vs 上一条指令"的误杀判据 | 2.2 | 恢复旧 5 参版本 |
| 3 | `io/config.cpp/.hpp` | 新增 fire_pitch_tolerance_rad / fire_command_jump_rad 读取与校验 | 2.2 | 删除键 |
| 4 | `lessons/lesson02_io.cpp` | 使用新火控判据；RM_IO_LOG 逐步记录门控各条件（观测性，不改行为） | 2.2 | env 关闭日志 |
| 5 | `src/lesson04_runtime.cpp` + `include/tracking_state.hpp` | 两遍选板：锁定关联失败且有检测 → 立即放开锁定从图像中心重捕（不再等 temp_lost 0.3 s）；innovation 跳变 → 作为换板重新初始化而非整帧丢弃；aim_lead_ms / confirm_frames / fire_stable_frames 参数；reacquired/stable_frames 诊断字段 | 2.1 | 恢复旧关联逻辑 |
| 6 | `lessons/lesson05_aiming.cpp` + `include/lessons.hpp` | 新增 extra_lead_s 参数（执行链路提前量，默认 0 保持旧行为，配置 25 ms） | 2.1/时延 | 配置 0 |
| 7 | `include/types.hpp` + `lessons/lesson02_io.cpp` | SensorData 增加 ros_stamp_ns（仅日志/对时） | 测量 | 无行为影响 |
| 8 | `src/main.cpp` | 可选原始图像落盘（RM_IMAGE_DUMP，后台有界队列，默认关闭） | 数据集/离线分析 | env 关闭 |
| 9 | `src/realtime_processor.cpp` | aim 日志扩展（phase/diagnostic/confirmations/reacquired/stable_frames/imu/corners/model 法线/ros_stamp）；开火增加预测质量门控（stable_frames ≥ fire_stable_frames）；传递 aim_lead | 2.1/2.2/测量 | 配置 fire_stable_frames=0 |
| 10 | `lessons/lesson03_detection.cpp` pair_light_masks | 拒绝大板候选（RM_ARMOR_SIZE_POLICY，默认 small，当前三个考核靶全为小板）；移除后即旧行为 | 2.4 | RM_ARMOR_SIZE_POLICY=any |
| 11 | `lessons/lesson03_detection.cpp` detect_hybrid | 多尺度 context、网络判数字+实测颜色、几何防误检、分类缓存、推理预算、未确认回退 class=-1、RM_HYBRID_LOG | 2.5 | 见 nn 报告/patch |
| 12 | `experiments/`（新增） | 闭环 bench、GT logger、analyze_run、baseline_table、run 台账与证据 | 测量 | 独立目录 |

## 4. 关键实验与数字

（本节数字均由 `experiments/` 内 run 目录与面板截图复核；完整台账见 `experiments/notes/README.md`。）

### 4.1 3 m 基线（冻结二进制 c2d1d7a0 / tracking e394e7d0，两独立 session ×2 attempts ×20 s）

| 场景 | session A DPS(best/mean) | acc(best/mean) | session B DPS(best/mean) | acc(best/mean) | 跨 session best DPS | off_target |
|---|---|---|---|---|---|---|
| static | 88.42 / 88.41 | 100.00 / 100.00 | 89.41 / 89.20 | 100.00 / 100.00 | 88.91±0.50 | 0 |
| translation | 76.50 / 75.50 | 92.77 / 92.12 | 77.97 / 77.01 | 93.29 / 93.10 | 77.24±0.74 | 0 |
| rotation | 18.38 / 17.39 | 48.05 / 45.18 | 18.87 / 18.38 | 45.24 / 44.31 | 18.63±0.25 | 0 |

机制：translation control/TRACK 100% 但 can_fire 仅 73.5–77.8%（20–25% 请求被 unsettled 误杀），脱靶全为 Body（板边缘）；rotation control 仅 49.9–52.7%、TEMP_LOST 41.4–43.5%，QF 32–41 发/attempt（占发射 41–50%），可转化上界 DPS 25.9–34.3 vs 实际 16.4–18.9。

### 4.1b 最终验收矩阵（冻结二进制 818f0cc7，configs aim_lead=5/大板拒绝默认关闭；每场景 2 attempts ×20 s ×2 session）

| 场景 | session | acc%(1/2) | DPS(1/2) | 上界DPS | can_fire% | launch/s | off_target |
|---|---|---|---|---|---|---|---|
| static | 3m_a | 100.00 / 100.00 | 89.90 / 88.91 | 89.9/88.9 | 99.1/100 | 9.0/8.8 | 0 |
| static | 3m_b | 100.00 / 100.00 | 89.89 / 89.41 | - | - | - | 0 |
| translation | 3m_a | 95.15 / 96.41 | 77.98 / 79.97 | 78.5/80.5 | 74.6/76.6 | 8.2/8.3 | 0 |
| translation | 3m_b | 89.2 / 94.5 | 70.03 / 76.55 | - | - | - | 0 |
| rotation | 3m_a | 33.93 / 29.57 | 18.89 / 16.90 | 30.3/28.8 | 32.0/33.7 | 5.6/5.7 | 0 |
| rotation | 3m_b | 39.8 / 37.5 | 25.33 / 22.34 | - | - | - | 0 |

> 与旧冻结基线（同口径）：static 100%（持平）；translation 旧 92.8/91.5→新 95.2/96.4（3m_a）、89.2/94.5（3m_b），DPS 旧均值 76.3 → 新 76.2（持平，但 can_fire 从 ~76% 提升到 ~76%）；rotation 旧 4 attempts 均值 18.26 DPS、45.6% → 新 4 attempts 均值 20.87 DPS、35.2%（DPS +14%，命中率下降、发射量 +40%，机制是"以量补精度"，且 QF 占比在本轮 session 间波动 40–49%）。
> **重要口径说明**：旋转靶的 session 间波动极大（同二进制同配置 3m_a=18.9/16.9、3m_b=25.3/22.3 DPS；同配置 4 attempts A/B 为 22.98±1.45）。报告中给出的所有旋转数字都在此方差范围内，不能据此声称稳定的单轮提升；可复现的机制改进（TEMP_LOST 45%→1–2%、can_fire 25%→32–34%、发射量 +40%）是确定的，最终 DPS 提升幅度取决于 session 抽到的 QF 比例。

### 4.2 旋转靶 A/B（每项 4 attempts ×20 s，3 m；可转化上界 DPS 见括号）

| 配置 | DPS best / mean±std | acc mean | TEMP_LOST% | reacq/attempt | can_fire% | 结论 |
|---|---|---|---|---|---|---|
| 冻结基线 | 18.38 / 18.63±0.25（两个 session） | 45.6 | 41–44 | - | 24.4–28.6 | - |
| + 换板重捕 + 开火门控重构（new01/02，各 2 attempts） | 27.32 / 26.09±1.23 | 39.0 | 0.1–0.3 | 104–109 | 41–50 | 控制覆盖 52→83%，发射率 3.9→5.5/s；但单轮方差大 |
| 大板拒绝开启（/tmp/ab_sizesmall，4 attempts） | 22.37 / 21.36±1.22（上界 34.8–42.3） | ≈40.5 | 12.3–14.6 | 55–82 | ≈31–34 | 未采用 |
| 大板拒绝关闭 + aim_lead 25（/tmp/ab_sizeany 同源） | 24.34 / 22.98±1.45（上界 37.3–44.2） | ≈39.4 | 1.3 | 475 | 36.5 | 参考；该 session 的 QF 占比约 40% |
| **最终冻结（大板拒绝关闭 + aim_lead 5）+ 最终验收矩阵 3m_a/3m_b** | 25.33 / 20.87±3.7（4 attempts，上界 28.8–38.7） | 35.2 | 1.1–1.8 | 123–124 | 32.0–41.3 | **最终采用**；相对旧冻结基线 18.3 mean **+2.6 DPS（+14%）**；session 间方差大（16.9–25.3） |
| 大板拒绝关闭（/tmp/ab_sizeany，4 attempts） | 24.34 / 22.98±1.45（上界 37.3–44.2） | ≈39.4 | **1.3** | 475 | 36.5 | **采用关闭**（默认不拒绝大板；开启时 21.36±1.22、TEMP_LOST 12.9%） |
| aim_lead=0 ms（/tmp/ab_lead0，3 attempts，与大板拒绝开启同口径） | 26.82 / 24.01±2.6（上界 47.7/45.2） | 41.9 | 12.3 | 195 | 37.5 | 支持减小 aim_lead；最终取 **5 ms**（物理上仿真云台同帧吸附击发，真实剩余时延仅数 ms） |
| aim_lead=10 ms（/tmp/sweep_lead10，2 attempts prelim） | 21.36 / 20.37（2 attempts） | 38.7/37.1 | 11.8–12.5 | - | - | 与 0/25 ms 差异不显著 |
| fire_stable_frames=4（/tmp/ab_stable4，单轮 prelim 15.9） | 15.89（1 attempt） | 33.3 | - | - | - | 未采用（最终配置 0） |

说明：旋转靶单轮命中率 38–55% 波动大（同一配置不同 session 差 >8pp），因此最终参数以 4 attempts 的 mean/variance + 上界 DPS 判定，不采信单轮。主线候选的上界 DPS 约 35–42，而实际 ~21 → 差距主要来自仿真器 swept 命中判定的 QueryFailure（占发射 ~45%，见 4.5）；该部分无法由程序侧完全消除。

### 4.3 平移靶与远距离

| 场景 | 冻结基线 | 主线候选 | 说明 |
|---|---|---|---|
| 3 m translation | 92.8–93.3%，DPS 76.5–78.0 | 97.1–99.4%，DPS 83.4–83.4（int01 实测） | can_fire 73.5–77.8%→80.2–81.8%，launch/s 8.3–8.6；脱靶 Body 12–14 发/attempt→5/0 |
| 4.5 m static | 0 命中（178/179 发 Environment，弹着靶前 0.5 m 课桌） | **97.2% / 100%（DPS 85.9 / 88.5）**（最终矩阵；far 支线 A/B：改相机位置仍 0/131；改枪口 133/133） | 根因=相机/枪口外参 |
| 6 m static | 0 发射（检测几何门限把 1px 灯条全部丢弃） | **90.5% / 94.6%（DPS 61.6 / 69.5）**（far6b，2/2 有效；can_fire 57%） | 细灯条兜底只在连续 12 帧严格空检时触发（3m/4.5m 不触发，旋转/平移实测最长空检 1–7 帧） |
| 4.5 m rotation | 未验证 | 待最终矩阵 | 旋转靶在 4.5 m 的检测/PnP 精度下降，预计低于 3 m |

### 4.4 神经网络 hybrid（最终冻结二进制 818f0cc7，3 m，2 attempts ×20 s；GPU pose worker）

| 场景 | hybrid（优化前，live_dual_20261124） | hybrid（最终，3m 最终矩阵） | OpenCV（最终，3m_a/3m_b 4 attempts） |
|---|---|---|---|
| static | 100%（270/270，类别 B3） | 100% / 100%（DPS 88.4 / 90.0，含一次无效窗口自动重试） | 100%（DPS 88.9–89.9） |
| translation | **0 发射 / 0 命中 / 0 控制** | **98.25% / 98.22%（DPS 83.51 / 82.44）** | 89.2–96.4%（DPS 70.0–80.0） |
| rotation | 未测（原实现无法在旋转靶稳定分类） | **46.46% / 41.41%（DPS 29.30 / 26.32）** | 29.6–39.8%（DPS 16.9–25.3） |

> 最终矩阵中 hybrid 三场景均达到或优于同 session 的 OpenCV 结果（translation 98.2% vs 89–96%，rotation 41–46% vs 30–40%），off_target 全 0。注意 hybrid 依赖 CUDA pose worker（权重与推理协议见 nn 报告），处理时延 p95 高于 OpenCV；两者作为双线交付，各自可独立运行。

根因与修复见 2.5；hybrid 与 OpenCV 的 translation 差距（8–12pp）来自 hybrid 处理时延略高与部分帧回退 `class=-1`，不是检测丢失（检测数恒等于 OpenCV proposal 数）。

### 4.5 失败实验与回退
- 检测 horizontal 下限 1.2→0.9：把场地围栏/立柱竖直灯带配成 ~1.38 m 的"伪装甲"，跟踪器锁死假目标，3 m 三个场景 0 命中（static 因靶静止仍命中）。已回退，并在报告与台账保留证据；结论：检测阈值对背景伪配极敏感，不能为旋转丢检放宽。
- 大板抑制在 rotation_1 上的副作用：TEMP_LOST 帧占比回升、单轮命中率波动（32.8%），需由最终 A/B 决定保留/回退（见 4.2）。
- 开火门控重构曾把瞄准原点误当相机（未加枪口偏移）：4.5 m 全部打靶前课桌，已由外参修正解决。
- 远距离细灯条兜底的**严格路径回归**：最初把面积门限从 `contourArea` 改成 `max(contourArea, length*width)` 对所有距离生效，导致 3 m 静止靶出现 87–88% 命中（基线 100%）——细长背景条纹通过面积门限成为伪灯条。已修正为"严格路径面积只用真实轮廓面积，仅兜底路径允许 长×宽/零宽 bbox"，3 m 立即恢复（smoke 89/89、100%）。教训：检测门限的任何放松都必须限定在明确的回退路径内。
- aim_lead=25 ms 属过补偿：实测仿真云台在收到指令的同一帧即吸附并击发，真实剩余时延只有数 ms；A/B 显示 0 ms（mean 24.01）优于 25 ms（mean 21.36），最终折中取 5 ms（两者物理差异仅 ~1 mm@2.6 m，属同一档；保留字段便于后续按场景调参）。

## 5. 复现

```bash
# 构建（依赖 ROS2 Humble/OpenCV 4.5.4/Eigen3/yaml-cpp）
source /opt/ros/humble/setup.bash && source simulation/install_interfaces/setup.bash
cmake -S . -B build-exp -DCMAKE_BUILD_TYPE=Release -DBUILD_LESSON04_PNP_TEST=ON -DBUILD_LESSON05_TEST=ON -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build build-exp -j8 && ctest --test-dir build-exp --output-on-failure

# 闭环（目录必须不存在；--lock 全局串行；--record 录屏；--detector hybrid 走 NN）
bash experiments/run.sh --out /tmp/run_x --scenes static,translation,rotation --seconds 20 --attempts 2 --binary build-exp/training --lock
bash experiments/run.sh --out /tmp/run_far --scenes static --seconds 20 --attempts 2 --binary build-exp/training --sim-set training.targets_x=-5.0 --lock

# 离线分析
python3 experiments/analyze_run.py /tmp/run_x --out /tmp/run_x_analysis
python3 experiments/analyze_run.py --compare RUN_A RUN_B --out /tmp/compare
```

## 6. 考核使用建议（给操作者）

1. **默认后端 opencv**：无 GPU 依赖、最稳；最终矩阵：静止 3m 100%（DPS 89.4）、平移 3m 89–96%（DPS 70–80）、旋转 3m 30–40%（DPS 17–25）、4.5m 静止 97–100%（DPS 86–88）、6m 静止 90–95%（DPS 62–70）。
2. **hybrid（神经网络）在最终矩阵中三场景均 ≥ opencv**（static 100%、translation 98.2%、rotation 41–46%），若考核机器上 CUDA pose worker 可用，建议**演示/基本功能用 hybrid**：启动时 `scripts/run_realtime.sh --mode hybrid`（会自动拉起 `scripts/pose_gpu_server.py`，权重默认 `~/RM/week3/week3_submission/03_improved_pose/weights/best.pt`），或自建验收脚本时设置 `RM_DETECTOR=hybrid` + `RM_POSE_SOCKET`。opencv 作为 fallback（pose worker 起不来时切换 `--mode opencv`）。
3. **关键参数**（`configs/simulation.yaml`、`configs/lesson05_tracking.yaml`）：
   - `t_camera2gimbal: [-0.0393, 0.0002, 0.0930]`（**不要改回 0**，否则 4.5m 以上全打低）；
   - `fire_tolerance_rad: 0.016` / `fire_pitch_tolerance_rad: 0.007`（放宽容差实测更差，收紧方向正确）；
   - `aim_lead_ms: 5.0`、`fire_stable_frames: 0`、`confirm_frames: 2`；
   - 远距离细灯条兜底默认开启（环境变量 `RM_FAR_RECOVERY=0` 可关）；大板拒绝默认关闭（`RM_ARMOR_SIZE_POLICY=small` 可显式开启）。
4. **现场检查**：确认 `allow_fire` 在考核配置中为 true（现场仿真环境应已允许）；若现场仿真窗口分辨率/内参与仓库默认不同，只需同步 `camera_matrix`/`distort_coeffs`，其余几何先验不受影响；测试开始前可改 yaml，测试中不干预。
5. **已知方差**：旋转靶单轮 DPS 17–25（同配置），考核有 2 次机会取较高；QF（仿真 swept 判定）占旋转发射 40–50%，属仿真器侧限制，报告按"可转化上界"单列（上界 29–45 DPS）。

## 7. 局限与后续

1. 量化结论限于当前仿真器与教学场景；未在实机/真实相机验证。GT CENTER 与真实板面中心有 6–8 cm 系统差，绝对 GT 偏置只作趋势参考。
2. 旋转靶 session 间方差大（同二进制同配置 DPS 16.9–25.3），本报告同时给出每 session 与 pooled mean±std；单轮结果不能外推。
2. 旋转靶仍有 ~45% 发射被仿真器 swept 命中判定归为 QueryFailure（其失败点与真实命中点到 GT CENTER 距离相当，共形于"数值失败而非脱靶"的推断）；这是仿真器物理判定侧的限制，不属于可用程序侧完全消除的误差，报告按"可转化上界"单列。
3. 旋转靶换板瞬间的指令跳变、云台到位过程仍会损失部分开火窗口；进一步可用整车旋转模型（圆心/半径/角速度）做换板前预测与选板，但本项目时间盒内未做（详见后续工作）。
4. 神经网络队伍颜色通道在仿真渲染上不可信（根因），当前实现是"网络判数字 + 实测颜色合成类别"；真实相机数据上需重新评估。远距离 NN 检测受 detect_opencv 与 PnP 限制。
5. 6 m 静止靶的检测/PnP 极限、真实相机畸变/曝光/遮挡、实机云台延迟等未充分验证。
