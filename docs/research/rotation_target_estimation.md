# 旋转靶/小陀螺：整车状态估计、命中时刻预测与选板开火策略（调研）

> 只做调研；未改代码、未编译、未跑仿真器。本文所有数字要么引自仓库内证据，要么在文中标注"待验证/估计"。

## 0. 约束与现状

仿真器固定量：`rotation_speed=2.0`、`damage_per_hit=10`、射频 10 Hz（弹速 25 m/s、弹丸冷却 0.1 s，见 [config.rs](simulation/simulator/src/config.rs#L350-L353)、[config.rs](simulation/simulator/src/config.rs#L456-L485)）；4.5 m 场景为 observer(-11)→targets(-6.5)，小装甲板水平半宽约 6.7 cm（[simulation.yaml](configs/simulation.yaml) 注释），弹速 25 m/s → 飞行 0.18 s；实测 image age p50 31.7 ms、结果 age p50 58.2 ms（[round12 报告](docs/round12_p1p2_report.md)）。板心方位幅度 r/d0=0.21/4.5=0.047 rad（≈61 px），横向命中容差 6.7 cm 对应相位 ±0.32 rad；命中提前量 = image_age 32 ms + aim_lead 5 ms + lead_bias 45 ms + 飞行 180 ms ≈ 0.26 s（[lesson05_tracking.yaml](configs/lesson05_tracking.yaml#L18)，[lesson05_tracking.yaml](configs/lesson05_tracking.yaml#L214)），对应相位 0.52 rad ≈ 0.33 个槽位，即约 1/3 的射击其"命中时刻最正对板"不是当前观测板。

现行链路：方位角域批量拟合（[rotation_model.cpp](src/rotation_model.cpp#L112-L529)）→ 槽位匹配与迟滞选板（[lesson04_runtime.cpp](src/lesson04_runtime.cpp#L1034-L1114)）→ 命中时刻最正对选板 + facing 门控（[lesson05_aiming.cpp](lessons/lesson05_aiming.cpp#L144-L244)、[realtime_processor.cpp](src/realtime_processor.cpp#L169-L204)）。W5 后运行时 rotation_used 76–79%（[README.md](README.md#L29)）；swept QF 修复后旋转面板命中率 90.97%/90.91%、DPS 70.03/69.53（[simulator_hit_detection_fix.md](docs/simulator_hit_detection_fix.md#L14-L15)），离线复算覆盖率 82–86%（[rotation_coverage_w5.md](docs/rotation_coverage_w5.md)）。

## 1. 技术清单

| # | 技术 | 原理一句话 | 文献/仓库 | 落地接口 | 预期收益（S3=静止3m、S6=静止6m、T=平移4.5m、R=旋转4.5m；幅度为本报告估计，需 A/B 验证） | 成本 | 风险与适配 | 验证（A/B） |
|---|---|---|---|---|---|---|---|---|
| 1 | 鲁棒相位拟合（换板事件初值 + Huber/IRLS + RANSAC） | 先用换板间隔定 ω 初值，再对 φ=φ0+ωt 做截尾最小二乘 | [Chernov 圆拟合](https://arxiv.org/abs/cs/0301001)、[skimage RANSAC](https://scikit-image.org/docs/stable/auto_examples/transform/plot_ransac.html) | `RotationEstimator::recompute()` 第 3–4 步（[rotation_model.cpp](src/rotation_model.cpp#L260-L407)） | R：rotation_used +5~10 pt，+2~4 DPS；S/T 0 | 12–16 h | 坏观测会拉偏 los（W5 已证）；需保留平移负向保护 | 离线 replay_rotation 逐门诊断 + 闭环 2 会话×2 attempts |
| 2 | 槽位数据关联（各向异性马氏门控 + π/2 分支） | 预测四槽板心，在 LOS 系按 3σ 门控关联，禁止跨板配错 | [awakening 匹配门控](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md) | `match_rotation_slot()`（[lesson04_runtime.cpp](src/lesson04_runtime.cpp#L694-L708)） | R：换板丢帧 -30~50%，+1~3 DPS | 8–10 h | 深度噪声 ±0.35 m 使等权欧氏门控误配 | 关联混淆矩阵 + reacquired 次数 |
| 3 | 整车误差状态 EKF（CT 模型 11–12 维） | 车心/速度/相位/角速度/半径/高度与四槽几何联合滤波 | [awakening](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)、[TUP armor_processor](https://github.com/tup-robomaster/tup-vision-2023-based/blob/main/src/vehicle_system/autoaim/armor_processor/README.md)、[Pulford 综述](https://arxiv.org/abs/1503.07828) | 新 `include/rotation_filter.hpp`，替换 `RotationEstimator` 批量拟合入口 | R：控制率 +3~5 pt，+3~5 DPS；T +0~1；S 0 | 20–30 h | 单目深度噪声须各向异性建模；Q/R 需离线标定 | 离线 NEES/残差 + 三场景互不退化硬门槛 |
| 4 | IMM（CV+CT+静止）与模型概率 | 多模型概率替代"验证误差阈值"，并给火控置信度 | [TUP IMM](https://github.com/tup-robomaster/tup-vision-2023-based/blob/main/src/vehicle_system/autoaim/armor_processor/README.md)、[IEEE 综述](https://ieeexplore.ieee.org/document/10033612) | `MotionBank`（[motion_predictor.hpp](include/motion_predictor.hpp)），替换 `turret_enabled` 开关逻辑 | T +1~2、R +1~2；核心是"不误用" | 20–24 h | 参数多、切换抖动；Round 12"离线好在线无效"教训 | 三场景 A/B，错误模型使用率必须下降 |
| 5 | 命中时刻期望伤害最大选板 | score=P_hit(φ)·投影面积·时间窗，取代"最大 facing+固定迟滞" | [sp_vision 轨迹视角](https://github.com/TongjiSuperPower/sp_vision_25/blob/main/readme.md) | `best_slot()/facing()`（[rotation_model.cpp](src/rotation_model.cpp#L45-L65)）、`preferred_slot`（[lesson04_runtime.cpp](src/lesson04_runtime.cpp#L1098-L1114)） | R：命中 +2~5 pt，+2~4 DPS | 6–8 h | 提前换板会打偏：30 ms lookahead 实测更差（[lesson05_tracking.yaml](configs/lesson05_tracking.yaml#L217-L221)） | 逐发归因（QF 单列）+ 2×20 s×2 会话 |
| 6 | 相位不确定度门控替代 facing 门控 | 选板正确时最正对板 facing≥0.707，0.5 门限永不触发；应门控 σ_φ | [strategy_audit.md](docs/strategy_audit.md#L186) | `impact_facing`→改 `impact_phase_sigma`（[realtime_processor.cpp](src/realtime_processor.cpp#L201-L204)、[types.hpp](include/types.hpp#L96-L108)） | R：车身/边缘命中减少，+1~3 DPS | 4–6 h | 双向都曾失败（放宽/收紧），需单项 A/B | shots、can_fire、非 QF 几何命中 |
| 7 | 提前量与链路延迟在线标定 | 用静止靶弹着与旋转相位残差辨识 image_age+bias+TOF | [IOP 视觉伺服延迟补偿](https://beta.iopscience.iop.org/article/10.1088/1361-6501/ae0e8f) | `lesson05_aiming` 的 dt 三项（[lesson05_aiming.cpp](lessons/lesson05_aiming.cpp#L122-L136)） | T +1~3、R +1~2 | 6–8 h | 单场景过拟合，换机/曝光需重标 | 静止靶弹着分布 + 旋转横向偏差 p50/p90 |
| 8 | 瞄中心等待 fallback | 估计失效时瞄转轴中心，板过中心线时开火 | [HNU 教程 §6.6](https://github.com/NeoZng/vision_tutorial) | `lesson05_aiming` 的 `rotation.valid=false` 分支 | R：断点覆盖 +1~3 DPS | 6 h | 与最正对策略需状态机切换 | 仅统计 rotation 无效帧的命中 |
| 9 | 半径/高度差在线辨识 | r 取 log 状态、各槽高度独立随机游走 | [awakening 状态定义](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)、[FYT rm_auto_aim](https://github.com/FaterYU/rm_auto_aim/blob/main/armor_tracker/README.md) | `RotationEstimate::radius/height` | R：俯仰残差 -30~50%，+0.5~1.5 DPS | 8–10 h | 单板观测下 r 不可观（教程 obsv 结论），只能慢收敛 | 与仿真真值对比 |
| 10 | 单灯条弱观测融合 | 无完整板时用单灯条 UVL 观测维持状态 | [awakening](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md) | 检测层 `lesson03_detection` + runtime `observe()` | R：覆盖 +3~5 pt，+1~2 DPS | 12–16 h | 检测层目前只输出完整板，改动跨模块 | 离线回放 + 覆盖率 |

### 1.5 选板三准则的直接回答

- **最正对**：选 |φ(t_hit)| 最小的槽位，等价于最大化投影面积与剩余正对窗口；本几何下就是"命中时刻正对枪口"的那块板。四槽对称时它必落在 ±45° 内，facing 恒 ≥0.707。
- **最快到达**：需比较云台转过的 yaw 与剩余窗口。相邻槽位方位差 ≤2·atan(r/d0)≈5.4°，而 2 rad/s 下每块板的正对扇区持续 0.785 s，云台只需 0.1–0.2 rad/s 跟随、换板跳变仅 0.095 rad（远小于云台常规机动行程），故本仿真器上"最快到达"不构成约束（真实车半径更大、d0 更近、转速 5–14 rad/s 才需要，见 P2）。
- **期望伤害最大**：E[伤害]=10·P_hit，P_hit≈P(|相位误差|<0.32 rad)×投影面积。目标纯旋转且四槽等半径时，"最正对"已近似最优，真正增量来自两点：按**命中时刻**而非当前时刻选板（0.26 s 提前量对应 0.33 个槽位，约 1/3 的射击会换板），以及用**相位不确定度**替代 facing 做门控。

## 2. 状态方程、观测方程与可执行伪代码

```text
状态（CT/整车，误差状态 EKF）：x = [cx,cy,cz, vx,vy,vz, psi, omega, r, h0..h3]
预测：c <- c + v dt ; v <- v + w_v ; psi <- psi + omega dt ; omega <- omega + w_w
观测：板 i 中心  p_i = c + r*[cos(psi+i*pi/2)*e1 + sin(psi+i*pi/2)*e2] + h_i*e_z
      板 i 法线  n_i = cos(psi+i*pi/2)*e1 + sin(psi+i*pi/2)*e2      (e1=转轴->枪口单位向,e2=横向)
      z_p = p_i + noise(R_par=0.35m, R_perp=0.02m) ; z_a = atan2(n_y,n_x)+noise(0.05rad)
方位角域（本项目现行、抗深度噪声）：sin(phi_j) = atan2(lateral,depth)*depth / r
选板：命中时刻 t_hit = t_img + image_age + tau_chain + tof(d)（不动点迭代）
      phi_k = wrap(psi + omega*(t_hit-t_anchor) + k*pi/2)   k=0..3
```

```text
# 鲁棒相位/角速度拟合（可直接落地到 rotation_model.cpp::recompute）
1  输入 (t_j,p_j,n_j), j=1..N, 1.2s 窗；los = 方位圆周均值（坏观测先按 |p_xy| 中位值剔除）
2  psi0 = 上一帧相位（无则 atan2(n_1)）；slot_j = round(wrap(atan2(n_j.y,n_j.x)-psi0)/(pi/2)) mod 4
3  omega0 = (pi/2) * median(Δslot/Δt)   # 换板事件定初值，2rad/s 时 ≈ pi/2/0.785 = 2.0
4  for dw in {-0.4..+0.4 step 0.1}:                       # 只需局部网格，不用 0.8~9 全域
5      phi_j = unwrap(atan2(n_j.y,n_j.x) - slot_j*pi/2, 预测 omega0+dw)
6      (phi0,omega) = LS(phi_j vs t_j)；res_j = phi_j - phi0 - omega*t_j
7      inlier = |res_j| < 0.15 rad；score = #inlier - 1e-3*|dw|
8  取最高分的 (phi0,omega, inlier)，在 inlier 上再 LS 一轮；若 |omega|<0.8 或
9  sigma_phi=sqrt(sum res^2/(m-2)) > 0.10 rad 或 inlier<8 或 法线方位跨度<18° -> invalid
10 转轴 c：c = median_j( p_j - r*[cos(phi_j)e1 + sin(phi_j)e2] )（用真实 phi，不用展开值）
```

```text
# 命中时刻期望伤害最大选板（lesson05_aiming.cpp 内层）
for k in 0..3:
    phi_k   = wrap(psi + omega*(t_hit-t_anchor) + k*pi/2)
    facing_k= cos(phi_k)                       # 命中时刻正对度（四槽恒有 >=0.707）
    sig     = phase_sigma                      # 拟合/滤波给出的 phi 标准差
    p_hit_k = erf(0.32 / (sqrt(2)*sig))        # |相位误差|<0.32rad 的概率（0.32=6.7cm/r）
    remain  = (pi/4 - |phi_k|)/|omega|         # 离开正对扇区剩余时间，2rad/s 时最大 0.39s
    slew    = |wrap(azimuth_k - yaw_gimbal)| / omega_gimbal
    score_k = p_hit_k * abs(facing_k) * [slew+0.05 < remain]
slot = argmax score;  迟滞：score_new > score_old + 0.10 才换板（否则沿用 preferred_slot）
fire  : |phi_slot|<0.35rad 且 sig<0.10rad 且 连续 3 帧同一槽位（替代 facing>=0.5）
```

**约束下的参数建议**（2 rad/s、换板 0.785 s、深度噪声 ±0.35 m、4.5 m）：拟合窗 1.2 s（1.5 个换板周期）、min 0.35 s、min_samples 8、ω 初值由换板间隔给、σ_φ 门限 0.10~0.12 rad、迟滞 0.10（现 0.10，30 ms lookahead 维持 0）、命中容差 0.32 rad/0.16 s、链路提前量取 image_age(32 ms)+aim_lead(5 ms)+bias(45 ms)+TOF(0.18 s)≈0.26 s，对 3 cm 横向精度要求 δt<0.07 s、对相位 0.32 rad 要求 δt<0.16 s（因此 45 ms 偏置标定是旋转靶的一等公民）；EKF 噪声建议 R_perp=0.02 m、R_par=0.35 m、R_yaw=0.05 rad，Q 加速度 PSD 1.5 m²/s³、ω 随机游走 1.0 rad²/s³、r 1e-4 m²/s，关联门限 χ²₂(0.99)=9.21。以上均为估计/待验证。

### 2.5 板切换数据关联与相位分支

观测只给出 ψ mod π/2（四块板法线相差 π/2，单板观测无法区分槽位），直接拟合会在换板帧跳 1.57 rad。做法：① 用当前 ψ、ω 预测四槽板心，在同一 LOS 坐标系内按"横向 3σ=6 cm、径向 3σ=1.05 m"做马氏门控，取最小距离槽位；门控失败不更新、只 coast，避免把另一块板当成新目标；② 分支选择 `branch=round((ψ_pred−ψ_obs)/(π/2))`，换板时槽位号跳变而 ψ 连续，故除相位外全部状态继承（TUP 的经验：换板只重置位姿角 θ）；③ 两板同帧可见时，两法线相差 π/2 可直接确定相对槽位、相对相位约束最强，应优先用它做一次强更新（绝对编号不重要，选板只用相对相位）；④ 坏观测按 W5 的距离一致性/圆内一致性/连续越界三联门剔除（[rotation_coverage_w5.md](docs/rotation_coverage_w5.md)）。

### 2.6 "打陀螺"实战策略

- **瞄中心等待**：只依赖转轴与 ω，槽位失效时仍可用；代价是必须在板过中心线（φ≈0）的瞬间开火，而弹丸飞行 0.18 s 内相位又走 0.36 rad，对开火时刻精度要求更高。
- **打最正对板**：依赖 ψ、ω、槽位三者都对；命中窗口 0.785 s > 提前量 0.26 s，所以必须按命中时刻选板（现行做法）。
- **预测换板时机**：用 t_switch=(π/2)/ω 与当前 φ 算出下一块板进入正对扇区的时刻，提前 1–2 帧起转，避免换板瞬间 0.095 rad 反向跳变造成云台超调（sp_vision 的"提前减速"思路）。
  推荐状态机：正常用"命中时刻最正对+相位门控"；估计连续无效 >0.3 s 切"瞄中心等待"；永不"追当前板"（换板即丢速度，Round 12 已证伪）。

## 3. "不值得做"清单

1. **三维代数圆拟合（Kåsa/Pratt/Taubin）做主估计**：深度噪声 0.35 m ≈ 1.7R，半径 0.21 m 与噪声同量级；Chernov 已指出代数拟合的系统偏差，只可做初值。
2. **纯 bearing-only 联合估计 d0/R/ω**：单板观测下方位角只有 sin 投影、窗口内方位幅度仅 ±2.7°，R 与 d0 强退化；HNU 教程用 `obsv()` 证明单板观测半径不可观，而 Clavard/Pignol 的圆弧 BOTMA 虽给出非机动观测者的可观性条件，仍要求较长的圆弧观测与批似然（[FUSION2011](https://ieeexplore.ieee.org/document/5977605)）。本场景已有 PnP 深度先验，纯 bearing 只会丢信息。
3. **最快到达/MPC 轨迹规划**（sp_vision 方案）：本仿真器相邻槽位方位差 ≤2·atan(r/d0)≈5.4°，云台 0.016 rad 到位门控已够，MPC 收益≈0。
4. **整车旋转模型用于平移靶/偏心小陀螺**：实测误用后命中 0–6%、GT 横向偏 0.56–0.71 m；只保留负向门控，不扩权。
5. **UKF/粒子滤波**：状态低维近高斯，PF 随机抖动会破坏开火门控；收益 <5%，仅列为 P2。
6. **学习式轨迹预测**：场景固定 2 rad/s，物理模型已覆盖；样本少、不可解释、在线成本高。
7. **背板/侧板"泼水"**：仿真器背向命中判车身 0 伤害，纯浪费弹丸。
8. **盲目放宽/收紧火控容差或堆射频**：Round 12 双向实测均下降；旋转瓶颈是相位正确性而非容差。
9. **"换板继承速度"**（Round 12 路线）：已实测 20.36/23.34 DPS < 基线 25.83，不重做。

## 4. 优先级

- **P0（1–2 周，确定性收益）**：1 鲁棒拟合（12–16 h）→ 6 相位门控（4–6 h）→ 5 期望伤害选板（6–8 h）→ 2 关联门控（8–10 h）。合计约 30–40 h，预期旋转 +3~6 DPS（加权 +1.0~2.1）。
- **P1（3–5 周）**：3 整车 EKF（20–30 h）→ 4 IMM（20–24 h）→ 7 延迟在线标定（6–8 h）。预期旋转再 +3~5 DPS，平移 +1~3。
- **P2**：8 瞄中心 fallback、9 半径/高度辨识、10 单灯条融合、UKF/PF。仅在 P0/P1 收益封顶（射速/几何命中已接近上限）后再做。

## 5. 三个最强开源/论文拆解

**① WUST-RM/awakening（整车误差状态 EKF）**（[estimation.md](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)）：状态含车心/速度/SO(3)/vyaw/log r/高度差，姿态右乘扰动注入；关键在"观测工作在图像平面"——完整板拆成左右两条 UVL（angle,cx,cy,length）观测，单板场景再加左右灯条深度差 DiffMeasure 补姿态约束，多观测 `update_multi` 联合更新。对本报的启示：用角点/灯条像素残差替代 PnP 位置残差，可绕开 ±0.35 m 深度噪声，是第 3 项的最优观测选择。

**② tup-robomaster/tup-vision-2023-based armor_processor**（[README](https://github.com/tup-robomaster/tup-vision-2023-based/blob/main/src/vehicle_system/autoaim/armor_processor/README.md)）：6 维 CT EKF `[xc,yc,zc,r,θ,ω]`，观测 `[x,y,z,θ]`；**板切换只重置 θ、其余状态继承**；四槽按 ±π/2 外推选板；中心用 Singer/CS 模型预测后"打中心、装甲板进入开火范围即开火"。该工程明确记录 IMM 已实现但未启用——与我们"模型库选择误差大就回退"的结论一致。

**③ 同济 SuperPower/sp_vision_25"轨迹视角"**（[readme](https://github.com/TongjiSuperPower/sp_vision_25/blob/main/readme.md)）：把选板+开火统一为"云台轨迹 vs 射击轨迹（目标轨迹提前 t_fly）的重合度"，DPS=射击窗口占比×射频×单发伤害，命中率≤轨迹重合度；换板处目标轨迹突变，规划器"提前减速"过渡；开火决策查 t_fire 后轨迹误差。这直接给出第 5 项的评价函数，也解释了为什么"固定提前量+最正对"能到 90% 但难再高。

## 6. 一句话结论

旋转靶的剩余空间不在"更花哨的模型"，而在三件事：**观测一致性（鲁棒拟合+各向异性关联）**、**命中时刻的离散选板正确性（相位分支）**、**用相位不确定度而非 facing 做开火门控**。三者叠加预期旋转 +4~8 DPS（加权 +1.4~2.8），且不触碰静止/平移的既有收益。

## 7. 检索记录（可复核）

本轮 web_search 共 32 条不同 query（含"RoboMaster 小陀螺 整车状态估计"、"bearing-only circular motion TMA"、"algebraic circle fit RANSAC"、"IMM coordinated turn"、"视觉伺服 延迟补偿"、"armor damage 规则"等），web_fetch 覆盖论文/仓库/官方文档 20 余次（含 2 个 PDF 被拒后改用 HTML 摘要页复核）。支撑本文的 6 个核心来源：[WUST-RM/awakening 状态估计](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)、[TUP armor_processor](https://github.com/tup-robomaster/tup-vision-2023-based/blob/main/src/vehicle_system/autoaim/armor_processor/README.md)、[同济 sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25/blob/main/readme.md)、[Pulford 机动目标跟踪综述](https://arxiv.org/abs/1503.07828)、[Chernov & Lesort 圆拟合](https://arxiv.org/abs/cs/0301001)、[Clavard/Pignol 圆弧 BOTMA](https://ieeexplore.ieee.org/document/5977605)。第四条技术主张另由 [HNU 视觉教程 §6.6](https://github.com/NeoZng/vision_tutorial) 与 [FaterYU/rm_auto_aim](https://github.com/FaterYU/rm_auto_aim/blob/main/armor_tracker/README.md) 交叉验证。
