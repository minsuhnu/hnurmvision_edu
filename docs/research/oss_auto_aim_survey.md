# RoboMaster 自瞄开源实现与竞赛方案全景调研（2023–2026）

调研：res-oss · 2026-11-30 · 检索 18 组关键词（rm_auto_aim、SMBU PolarBear、sp_vision_25、小陀螺、延迟补偿、能量机关、关键点、整车 EKF、armor pose estimation 等）、抓取 20+ 来源。收益为"本项目日志 + 公开资料"的估计而非实测，未验证项标"待验证"。

**一句话结论**：2023–2026 强队的共同演化是"灯条几何 → 四点关键点网络 + 整车状态 EKF + 显式延迟预算"。本项目（Daedalus 仿真）的双线检测、解析式整车旋转模型、运动模型库已接近开源上限（判断），剩余可迁移收益集中在四件事：**弱观测（单灯条）接入、鲁棒重拟合、降自由度 PnP、跨线角点仲裁**。

### 0.1 开源生态现状（按队伍，2026-11 检索）

上交 [SJTU-RM-CV-2019](https://github.com/Romitavia/SJTU-RM-CV-2019) 与哈工大 [LANGYA AutoAim_HUST](https://github.com/XianMengxi/AutoAim_HUST)、威海 HERO 2026 技术报告仍以"PnP+KF+弹道"传统链路为主；西交 2026 开源重心在雷达（[笃行雷达开源](https://bbs.robomaster.com/article/1940695)）；南理工 Combat 把视觉轨迹与前馈交给 [LQR+ESO 云台控制](https://bbs.robomaster.com/article/1935544)；东南大学 [simple_aim](https://gitcode.com/seu-cx-solaris/simple_aim) 直接裁剪 sp_vision_25 做 OpenCV 教学版；东北大学 T-DT 2025/2026 开源以[雷达与哨兵定位](https://bbs.robomaster.com/article/803954)为主，独立自瞄仓库待验证；西交利物浦 GMaster 的[四点装甲/五点能量机关模型](https://github.com/zRzRzRzRzRzRzR/YOLO-of-RoboMaster-Keypoints-Detection-2023)是 2023 年最完整的关键点方案；SMBU 北极熊以 PB_RM_Vision 视觉系统为入口，GitHub 组织下现只有 `auto_aim_interfaces`、`pb2025_infantry_ws`，未见独立 `auto_aim` 仓库（待验证）。时间线很清楚：2023 年灯条几何+PnP+9 维 EKF → 2024–2026 全面转向四点关键点网络+整车 EKF+延迟预算 → 2026 叠加线性空气阻力、前哨站高低差与槽位匹配。

### 0.2 检测结构三条路线

①纯灯条几何（颜色差分→灯条筛选→两两配板），毫秒级、可解释，但受光照/距离影响，本项目 Model1 属此类；②单阶段四点关键点网络（YOLO-Pose 直接回归 TL/BL/BR/TR），代表为 GMaster 2023（约 2.05 万张训练图）、深大 RobotPilots、北科大 Reborn，本项目 Model2 的 14 类=7 标签×2 色、640 输入、80/40/20 三尺度属此类；③两阶段"车辆检测→装甲 ROI 精检"，雷达/哨兵常用。关键点路线把"角点选择"从几何规则变成回归目标，天然规避跨板伪配对——这正是本项目 Round13 查出的旋转靶 38.6% 伪板心根因。状态量取法上，9 维（板心+半径+yaw/vyaw）够用、13 维（加 SO(3) 与非 yaw 姿态）更稳，本项目的解析式 5 参（C,R,ω,φ,h_k）是最小集。

## 1 技术清单

表中"静止3/6m、平移、旋转"指四项面板（权重 20/20/25/35）；"pp"=百分点；成本为人时。

| # | 技术 | 原理一句话 | 文献/仓库 | 本项目落地接口 | 预期收益 | 成本 | 风险与仿真适配 | 验证（A/B） |
|---|---|---|---|---|---|---|---|---|
| 1 | 旋转观测一致性预筛 | 用距离中位数、圆内比例、连续越界帧数剔除坏 PnP 与跨板伪配对 | [WUST awakening 状态估计](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md) | `RotationParameters.max_depth_deviation_m / phase_max_lateral_ratio / max_lateral_outlier_run / latch_s`（[rotation_model.hpp](../../include/rotation_model.hpp)，默认关） | 旋转 +3~6 DPS | 2–4h | 阈值随 3/6m 深度噪声漂移；过紧丢真样本 | 直接开 [rotation_cov.yaml](../../configs/lesson05_tracking_rotation_cov.yaml) stage-2，2 会话×2 attempts；非 QF 几何命中为硬门槛，平移做负向保护 |
| 2 | 鲁棒重拟合 | 整窗被单个坏样本否决时，按 3×1.4826×MAD 剔除后重拟合一次 | [awakening](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)、[rm.cv.fans adaptive_ekf](https://github.com/julyfun/rm.cv.fans) | `RotationEstimator::recompute()`（[rotation_model.cpp](../../src/rotation_model.cpp)） | 旋转 +4~6 DPS（内部离线估 44→50） | 8h | 重拟合抖动/相位跳变，需 latch 450ms 兜底 | 同一 `aim.jsonl` 离线 replay + 闭环 2×20s |
| 3 | 单灯条 UVL 弱观测 | 整板不可见时，用单灯条的角度/中心/长度残差更新整车状态 | [awakening UVLMeasure](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md) | `update_lightbar_track()` 增 bar-only 分支 + 观测缓冲（[tracking_state.hpp](../../include/tracking_state.hpp)） | 旋转 +2~5 | 24h | 伪灯条污染相位；单目长度噪声大 | 旋转 A/B + 平移/静止负向保护 |
| 4 | 降自由度 PnP | 用官方 roll=0、pitch=15° 安装先验，把 6DoF 降为 yaw 一维搜索，消 IPPE 二义性 | [rmoss issue #13](https://github.com/robomaster-oss/rmoss_contrib/issues/13)、[rm.cv.fans top_model.cpp](https://github.com/julyfun/rm.cv.fans) | `solve_pnp_observation()` 后置或新增 solver（[tracking_state.hpp](../../include/tracking_state.hpp)） | 静止6m/平移 +0.5~1.5pp，旋转法线 +1~2 | 8h | 侧视/斜视板先验变差，需按 \|yaw\| 门控 | 同帧 IPPE vs yaw-only 误差对照 + 三项 A/B |
| 5 | IPPE 双解时序支解 | 把两解重投影差与法线先验累计为跨帧证据，锁定正确支解 | 本项目 [PnpBranchState](../../include/tracking_state.hpp)；rm.cv.fans | `pnp_joint_selection / pnp_branch_margin_px`（默认关） | +0.5~2pp（远距/侧视） | 6h | 证据饱和不足时来回切 | 静止6m+旋转，统计逐帧支解正确率 |
| 6 | 槽位二分图匹配 | 用马氏距离 + DFS 把观测分配到 4 槽位，换板不重锚 | [Climber_Vision_26](https://github.com/CCZU-Climber/Climber_Vision_26)、[QD_Vision2026](https://bbs.robomaster.com/article/1938357) | 换板匹配与 `aim_slot`（[lesson04_runtime.cpp](../../src/lesson04_runtime.cpp)） | 旋转控制率 +1~3 DPS | 12h | 槽位误配导致瞄点 0.3m 跳 | 旋转 reacquired 次数、命中率、DPS |
| 7 | 跨线角点仲裁 | 模型2 关键点通过重投影/一致性检验后作为模型1 的 PnP 输入 | [XJTLU GMaster 四点模型](https://github.com/zRzRzRzRzRzRzR/YOLO-of-RoboMaster-Keypoints-Detection-2023)、[sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) | `hybrid_detection()` → `PnpInputSource::VerifiedPhysicalKeypoints`（[hybrid_classifier.cpp](../../src/hybrid_classifier.cpp)） | 旋转 +2~4，hybrid +1~2 | 12h | 异步延迟；两线角点系统性偏差 | 同帧角点差 <3px 才融合；双线各 2×20s |
| 8 | 四点几何自检 | 对角线/边长比/关键点顺序/颜色一致性一票否决伪四点 | [XJTLU GMaster](https://github.com/zRzRzRzRzRzRzR/YOLO-of-RoboMaster-Keypoints-Detection-2023)、[深大 RP-26Rune](https://bbs.robomaster.com/article/1939101) | `hybrid_classifier.cpp` Candidate + `valid_armor()` | 静止6m +1~2、hybrid +1~3 | 6h | 漏检；低置信帧误杀 | 6m 静止 + 背景灯回放 A/B |
| 9 | 延迟预算单参数 | 图像传输/推理/通信/云台延迟合成一个可标定量 τ，按 `t_hit=t_stamp+τ+t_fly` 预测 | [sp_vision_25 延迟段](https://github.com/TongjiSuperPower/sp_vision_25)（~15ms）、[RMVL 预测量 K/B/SHOOT_B](https://cv-rmvl.github.io/docs/1.0.0/d1/d40/tutorial_autoaim_gyro_predictor.html） | `TrackingParameters::aim_lead_s` + 日志 result_age（[tracking_state.hpp](../../include/tracking_state.hpp)） | 平移 +1~2（待验证） | 4h | 本项目 25ms 已 A/B 过补偿，只能小幅 | τ 三档扫描 × 2 attempts |
| 10 | 整车 ESKF | 13 维误差状态统一静态/平移/旋转与单灯条观测，替代解析相位拟合 | [awakening 状态定义](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md) | `RotationEstimator` → 新 `ArmorTrackEKF` | 旋转 +2~5（长窗） | 40h | 单目深度噪声、伪观测；与 MotionBank 冲突 | 离线 replay 先行，闭环延后 |

## 2 关键公式与伪代码

**A. 命中时刻四槽位预测与选板**（可直接替换现有 `best_slot` 调用）：设 anchor 时刻 `t_a` 的相位 `φ_a`、角速度 `ω`、转轴 `C`、半径 `R`、槽位高度 `h_k`，枪口 `p_g`：
```text
t_hit = t_stamp + τ_img + τ_proc + τ_comm + τ_gimbal + t_fly(d)
φ_k   = φ_a + ω·(t_hit − t_a) + k·π/2,  k=0..3
p_k   = C + R·[cos φ_k, sin φ_k, 0]ᵀ + [0,0,h_k]ᵀ
n_k   = [−cos φ_k, −sin φ_k, 0]ᵀ          # 朝外法线
k*    = argmax_k n_k·(C − p_g)/‖C − p_g‖  # 只选命中时正对的板
若 |facing_k* − facing_cur| < 0.10（≈6°）保持当前板（迟滞）；facing 只作选板评分，不作 DPS 门控（见 §3.1）
```
**B. 鲁棒相位拟合 + 单样本剔除重拟合**：`δ_i` 为板心相对"枪口→转轴"的横向夹角，`sin φ_i = δ_i·d0/R`；对 `ω` 网格搜索使残差 `r_i = φ_i − (φ_a+ω(t_i−t_a))` 的截尾 LS 最小。若 `RMS>0.20 rad`：剔除 `max|r_i|` 的单样本、重拟合一次；仍不通过则整窗 `valid=false`（交给 latch 外推）。
**C. 降自由度 PnP（yaw-only）**：物点 `P_i`（板面共面），固定 `R = Rz(ψ)·Ry(15°)`、平移由板中心给出，最小化
`J(ψ)=Σ_i‖π(K·(Rz(ψ)Ry(15°)P_i + t)) − u_i‖²`，一维黄金分割（20 次迭代 ≈0.1ms）；"用重投影残差 + 法线先验置信度在 IPPE 双解与 yaw-only 解之间联合选择"。
**D. 延迟–弹道耦合**：
```text
repeat: t_fly = flight_time(v0, r(t_hit), z(t_hit))
        t_hit = t_now + τ_total + t_fly
until |Δt_hit| < 1 ms
```
**E. 选解伪代码**：
```text
for cand in IPPE(2) ∪ {ITERATIVE if enabled}:
    cost = rmse_px + λ1·penalty(normal prior) + λ2·(branch_score<0)
joint = argmin cost;  score ← 0.85·score + margin(joint, best_other)
if |score| > 4.0: branch 切换；|score| < 0.5 时保持上一帧支解
```

**F. 坐标与云台补偿**：相机系 X 右/Y 下/Z 前，云台系 FLU（X 前/Y 左/Z 上），`X_gimbal = R_cg·X_cam + t_cg`；图像时间戳与云台四元数按时间最近邻+线性插值对齐（[pose_history.hpp](../../include/pose_history.hpp)），目标先转到惯性系再做滤波与预测，最后把指令角转回云台系。

### 2.1 代码级可复用技巧

- **配对门限**：小板 `bar_horizontal ≤ 3.0`（实测小板 2.55、跨板伪配对 3.2–3.8），灯条 <14px 时比例门限失效应停用（[types.hpp](../../include/types.hpp)）。
- **距离门限**：`max_target_range_m=8` 挡掉 10–34m 的场地伪装甲，避免关联锚点被甩飞、跟踪永远停在 DETECTING。
- **竖直偏置**：单目 PnP 板心系统性高 41mm（3m/6m 一致，p10–p90<1mm），用 `aim_vertical_bias_m` 下压，远距再叠距离 EMA。
- **迟滞与提前**：选板迟滞 0.10（≈6°）+ 换板提前 30ms（`aim_slot_lookahead_s`），避免两块板交替时瞄点每帧跳 0.3m。
- **时间与延迟**：全程单调时钟；`aim_lead` 只补"图像年龄+飞行时间"，额外延迟用 A/B 标定（本项目 25ms 已证过补偿，取 5ms）。
- **数值**：角度一律 `std::remainder` 归一化；KF 用各向异性 R（深度 0.35m、横向 0.02m）；深度只 EMA 后用于弹道，不进角度结算。

## 3 "不值得做"清单（明确否决）

1. **继续调开火门控提 DPS**：`DPS=10×10×控制率×...`，弹丸免费、射频固定 10Hz，被门控的每一发期望伤害 `P_hit×10>0`，门控只改变命中率这一展示指标（[round20 结论](../round20_research_synthesis.md)）。禁止再动 `fire_tolerance_rad/fire_min_facing/fire_stable_frames`。
2. **FFT/周期测量反小陀螺**：社区已指出锯齿波形下频谱峰不明显（[JachinShen 反小陀螺](https://jachinshen.github.io/robomaster/2019/09/10/RoboMaster-2019-%E5%8F%8D%E5%B0%8F%E9%99%80%E8%9E%BA.html)）；本仿真 ω 固定 2 rad/s、1.2s 窗仅 1.5 周期，整车模型已足够。
3. **云台 MPC/五次多项式轨迹规划**：[sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) 在真车有效（TinyMPC<1ms），但本仿真云台是 2.5 rad/s 限速 slerp、无加速度约束，平滑即纯滞后。
4. **亚像素灯条端点精修**：合成图误差降 1/3~1/6，但仿真灯条为平顶+辉光，50% 剖面外移、板长估大；本项目 A/B 实测旋转 −6pp、平移 −13~16pp，已默认关闭（[lightbar_subpixel.md](../lightbar_subpixel.md)）。
5. **能量机关/打符**：四项面板不计分；2025 规则删除符外框灯条、2026 规则又改装甲模块，投入无回报（[RM2026 规则解读](https://bbs.robomaster.com/article/1969314)）。发布侧同理不做"每结果单发"（已 A/B 否决，仅保留开关）。
6. **更大 backbone / 双相机 / 端到端回归云台角**：1600×900 固定视角、3–6m、小板约 40px，瓶颈是时序与延迟不是容量；且本任务禁 GPU。
7. **ROS2/iceoryx 零拷贝重构**（[jlu_vision_26](https://github.com/Fskaaaaaaaa/jlu_vision_26) 风格）：单进程闭环评测无收益，仅真机；成本远大于收益。
8. **全局低阈值兜底 / mesh 精修加迭代**：Round13 已证伪（伪观测使平移 66.2%、旋转回退），保留 ROI 兜底即可。

## 4 优先级

- **P0（本周，≤8h/项，证据已就绪）**：#1 旋转一致性 A/B、#2 鲁棒重拟合、#4 yaw-only PnP、#5 支解联合选解。
- **P1（1–2 周）**：#3 单灯条、#6 槽位匹配、#7 跨线仲裁、#8 四点自检、#9 延迟预算。
- **P2（大改/探索）**：#10 整车 ESKF；另可做"逐发反事实重放"工具，把门控/模型 A/B 从 10min×4 项降到一次离线分析。

## 5 三个最强实现拆解

1. **[TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)**（2025，MIT，753★）：①"轨迹视角"理论 `yaw_shoot(t)=yaw_target(t+t_fly)`，开火判据查 `t_fire` 后的轨迹误差；②EKF 整车状态（旋转中心/速度/yaw/vyaw/半径/高度差），延迟除飞行时间外全部合成约 15ms 单参数；③规划器（TinyMPC 或五次过渡）在换板前提前减速。国赛最高命中 39.6%、300HP/2m 击杀 8–10s。**对本项目**：延迟预算与换板提前量思想可直接迁移，但其决策收益依赖"开火有代价"，不可照搬。
2. **[chenjunnn/rm_auto_aim](https://github.com/chenjunnn/rm_auto_aim)**（MIT，ROS2）：9 维 EKF `x=[x_c,y_c,z,yaw,v_x,v_y,v_z,v_yaw,r]`，`ArmorsNum{NORMAL_4,BALANCE_2,OUTPOST_3}`，换板 `handleArmorJump` 重锚；检测→跟踪→目标三段。**对本项目**：最小可用基线与坐标约定（云台中心原点、IMU 上电 yaw 为 X 轴）值得沿用；缺点是无弱观测、换板重初始化，正是 #2/#3 的空间。
3. **[WUST-RM/awakening](https://github.com/WUST-RM/awakening)**（2026）：13 维 ESKF `[c,v,rot_z,vyaw,log r1,log r2,h,rot_y,rot_x]`，观测直接建在**图像平面**（UVL 单灯条 + 深度差），误差状态 SO(3) 右乘注入，NUC 端到端 6–8ms。**对本项目**：单灯条与图像平面残差是旋转靶剩余收益的最大来源；但全套替换成本高，先做 #2/#3 的局部化版本。

论文侧可作答辩引用而非实现蓝本：[arXiv 2312.05055](https://arxiv.org/abs/2312.05055) 把 YOLOv5+DeepSORT+PID/FIR 用于 EP 级别，工程参考有限；哈工程 2022《基于卡尔曼滤波的目标识别跟踪与射击系统设计》给出 PnP→KF→弹道→云台四段式与实测命中数据（[期刊页](https://bzxb.cqut.edu.cn/html/202211/2096-2304(2022)11-0286-11.html)直连受限，仅按检索摘要引用，完整数据待核验）。

## 6 主要来源

- [awakening 状态估计文档](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md) · [awakening 仓库](https://github.com/WUST-RM/awakening)
- [sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25) · [架构分析](https://hysenlabs.com/projects/tongjisuperpower-sp-vision-25)
- [rm_auto_aim](https://github.com/chenjunnn/rm_auto_aim) · [rm_vision](https://github.com/chenjunnn/rm_vision)
- [rm.cv.fans（LMTD/watergun）](https://github.com/julyfun/rm.cv.fans) · [RMVL 整车预测教程](https://cv-rmvl.github.io/docs/1.0.0/d1/d40/tutorial_autoaim_gyro_predictor.html)
- [XJTLU GMaster 四点模型](https://github.com/zRzRzRzRzRzRzR/YOLO-of-RoboMaster-Keypoints-Detection-2023) · [Climber_Vision_26](https://github.com/CCZU-Climber/Climber_Vision_26)
- [rmoss issue #13（降自由度）](https://github.com/robomaster-oss/rmoss_contrib/issues/13) · [反小陀螺](https://jachinshen.github.io/robomaster/2019/09/10/RoboMaster-2019-%E5%8F%8D%E5%B0%8F%E9%99%80%E8%9E%BA.html)
- [arXiv 2312.05055（EP+YOLOv5）](https://arxiv.org/abs/2312.05055) · [哈工程卡尔曼自瞄论文](https://bzxb.cqut.edu.cn/html/202211/2096-2304(2022)11-0286-11.html)
- [SJTU-RM-CV-2019](https://github.com/Romitavia/SJTU-RM-CV-2019) · [HUST LANGYA AutoAim](https://github.com/XianMengxi/AutoAim_HUST) · [南京理工 Combat 云台控制](https://bbs.robomaster.com/article/1935544)
- [T-DT 2025 雷达开源](https://bbs.robomaster.com/article/803954)（本次检索范围内 T-DT 开源以雷达/哨兵定位为主，独立自瞄仓库待验证）
- [SMBU PolarBear 组织](https://github.com/SMBU-PolarBear-Robotics-Team)：GitHub 上现有 `auto_aim_interfaces`、`pb2025_infantry_ws`，未发现独立 `auto_aim` 仓库（2026-11-30 检索，待验证）