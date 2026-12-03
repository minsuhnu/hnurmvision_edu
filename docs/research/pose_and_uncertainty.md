# PnP 位姿解算、镜像解与不确定性传播

> 范围：仅调研与方案，不改代码。文中 DPS 幅度均为**估计值（待 A/B 验证）**，非实测。项目内数据引用自仓库既有实验/配置，外部技术主张均给链接。

## 0. 结论先行

当前链路（IPPE 双解 → 重投影+常数安装角排序 → 网格精修 → 各向异性 KF / 整车旋转模型）已经足够"正确"：把"多帧支解投票"接进闭环后旋转命中率 59.8%→57.7%、DPS 42.8→40.3（[experiments/pose_compare/README.md:54-82](../../experiments/pose_compare/README.md)），说明瓶颈不是"换 PnP 求解器"。真正的增量在三点：① 把安装角/旋转模型预测法线从"常数、1 px 量级"升级为**协方差归一化的帧级正则**；② 把 6×6 位姿协方差解析地传到滤波器 R 与旋转估计器权重；③ 用**单帧似然比 + 病态性指标**做门控，替代已失败的多帧投票。三项合计约 20 人·时，预计只对旋转项有 1–3 DPS 量级收益（该项权重 35%，且当前 41–46 DPS/56–61% 是四项中唯一还有空间者；近/远静止 90–92 DPS/100% 已饱和）。

## 1. 技术清单

### 1.1 求解器对比与适用条件（据 [OpenCV 文档](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html) 与项目蒙特卡洛）

- **IPPE**：要求 ≥4 个共面点，闭式返回 2 个解；近距离/大目标时可分辨，远距离/小目标近仿射时两解不可分。本项目 4 个虚拟灯条点恰好共面，IPPE 是正确默认。
- **EPnP**：O(n) 非迭代单解，任意构型可用，但不保证最优，平面/准平面稳定性弱于 IPPE（[cvlab-epfl/EPnP](https://github.com/cvlab-epfl/EPnP)）。
- **SQPnP**：全局最优、对共面构型同样成立、可返回多解，代价高于闭式法（[ECVA](https://www.ecva.net/papers/eccv_2020/papers_ECCV/html/1969_ECCV_2020_paper.php)）。适合做**离线真值对照**，不适合每帧上线。
- **ITERATIVE**：LM 迭代，共面点需 ≥4 点初值（单应分解）、非共面需 ≥6 点，不保证全局；项目 MC 中错支率 29–48%，最差。
- 结论：**保留 IPPE；SQPnP 只做离线对照；EPnP/迭代法不替换**（见 §3）。

### 1.2 技术清单表

| 技术（原理一句话 + 文献） | 本项目落地接口 | 预期收益（近静/远静/平移/旋转） | 成本 | 风险与仿真适配性 | A/B 验证 |
|---|---|---|---|---|---|
| **T1 帧级法线正则**：GN 代价加 3 行"预测法线"残差，权重按法线方差归一化，抑制镜像支与斜视 yaw 抖动（[IPPE](https://github.com/lz89/IPPE)、[RM 降自由度解法](https://github.com/robomaster-oss/rmoss_contrib/issues/13)） | 现为常数 2 行：[`lesson04_runtime.cpp:201-209`](../../src/lesson04_runtime.cpp)；预测源 [`rotation_model.hpp:38`](../../include/rotation_model.hpp)；参数 `expected_model_normal_z` | 0 / 0 / 0 / **+1~3**（rotation_used 与换板瞬间 yaw；模型无效时退化为现值） | 6–8 | 与旋转估计循环依赖：只用 t−1 预测、`rotation_streak≥N` 才启用；直立仿真靶上倾角先验强，真车 roll/pitch 未知 | 默认关；离线 replay `aim.jsonl` 复算 rotation_used/法线残差，再闭环旋转 2×20 s |
| **T2 协方差传播→自适应 R**：Σ_ξ=(JᵀΣ_z⁻¹J)⁻¹，位置协方差投影后替换固定 20/350 mm 噪声（[MLPnP](https://arxiv.org/abs/1607.08112)、[Solà micro Lie](https://arxiv.org/abs/1812.01537)） | 新增 `pose_covariance()`；替换 [`target_filter.cpp:65-72`](../../src/target_filter.cpp) 的 R；[`target_filter.hpp:20-21`](../../include/target_filter.hpp) 的 σ 降为下限 | 0 / 0 / **+0.5~2** / 0~+1 | 8–10 | 正视时深度-偏航强耦合使 Σ 病态，需特征值 clamp；模型点是近似 AABB，须叠加尺寸系统项 | 离线用 `gt.jsonl` 算 NEES/χ²；闭环看 lateral_outlier 触发数与 can_fire |
| **T3 单帧镜像解判据**：用双解 ΔRMSE 的似然比判定"不可分"，不可分时只用先验、不分叉（[IPPE README](https://github.com/lz89/IPPE)、[VISP 讨论](https://github.com/lagadic/visp/discussions/1057)） | [`lesson04_tracking.cpp:215-307`](../../lessons/lesson04_tracking.cpp) 的 `PnpResult.ambiguity`；排序 [`lesson04_runtime.cpp:811-840`](../../src/lesson04_runtime.cpp) | 0 / 0 / 0~+1 / **+1~2** | 3–4 | 阈值依赖仿真噪声（实测 σx=0.30、σy=1.88 px），需按距离分段；不能替代网格精修 | 复用 `pose_compare` 蒙特卡洛（150×20 trials）扫阈值，闭环只在旋转靶开 |
| **T4 4 点病态性指标与降级**：Σ_ξ 条件数 + 像素跨度 + 似然比 → 近仿射/远距/边缘板判据，坏位姿不进更新（[IPPE](https://github.com/lz89/IPPE)、[共面构型](https://homepages.inf.ed.ac.uk/rbf/CVonline/LOCAL_COPIES/QUAN/node8.html)） | `PnpResult` 加 conditioning 字段；miss 分支 [`lesson04_runtime.cpp:939-945`](../../src/lesson04_runtime.cpp) | 0 / 0 / 0 / +0.5~1（已有 8 m 距离门限；再用条件数/RMSE 判据剔除边缘板伪观测，现存 8–15 m 伪板约占旋转会话 5% 帧） | 3–4 | 门限过严降覆盖；仿真伪观测分布需离线标定 | 历史 `aim.jsonl` 统计伪观测，闭环对比 rotation_used/DPS |
| **T5 已知 roll/pitch 的 1-DOF yaw 求解**：安装角固定后只剩 yaw+平移，一维搜索 + 平移线性 LS，代价单峰（[RM 实测](https://github.com/robomaster-oss/rmoss_contrib/issues/13)、[Kukelova 已知竖直方向](https://dl.acm.org/doi/10.5555/1965992.1966010)） | 新增 `solve_pnp_yaw_only()`，作为 [`lesson04_tracking.cpp:215`](../../lessons/lesson04_tracking.cpp) 的 fallback | 0~+0.5 / 0~+0.5 / 0~+0.5 / 0（主要买鲁棒性） | 6–8 | 仿真靶直立、真车有姿态；单峰性无理论保证（原帖也承认偶发） | 与 IPPE+mesh 在 3/4.5/6 m 比 yaw p90（离线） |
| **T6 深度/竖直系统偏置标定**：z∝fW/w，虚拟 AABB 与真实板面尺寸差+灯条端点"呼吸"造成乘性偏置（[透视几何](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)；项目实测 41 mm 竖直偏置） | 扩 [`tracking_state.hpp:189-192`](../../include/tracking_state.hpp) 的 `aim_vertical_bias_m` 为 (scale,bias)；配置当前 32 mm（[config](../../configs/lesson05_tracking.yaml)） | 0 / 0 / 0~+1 / 0（静止项已满） | 3–5 | 仿真 GT 拟合易过拟合；真实比赛须现场标定；在线不得用 GT | 离线 replay 分距离看 z 偏差；闭环看 can_fire/弹着分布 |
| **T7 SE(3) 误差状态位姿滤波**：状态含 SO(3) 右乘扰动+平移，观测为 PnP 位姿+Σ（[Solà ESKF](https://arxiv.org/abs/1711.02508)、[WUST-RM 整车 ESKF](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)） | [`target_filter.cpp`](../../src/target_filter.cpp) 6 维状态扩为姿态块或新 PoseFilter | 0 / 0 / 0 / 0~+1 | 12–16 | 与整车旋转模型职责重叠、可观性差，复杂度高 | 离线姿态 RMSE/NEES；闭环谨慎 A/B |

## 2. 关键公式与伪代码

### 2.1 像素噪声 → 位姿协方差 → 滤波器 R

记右扰动 ξ=(δθ, δt)∈R⁶：R←R·Exp(δθ)、t←t+δt；第 i 个模型点 X_i 逆投影 u_i=π(RX_i+t)。一阶传播：

- J_i = ∂u_i/∂ξ = J_π(X_c)·[−R[X_i]ₓ, I₃] ∈ R^{2×6}，J_π 为 2×3 投影雅可比；
- Σ_z,i = diag(σx², σy²)（实测 0.30/1.88 px；或用残差估 σ̂²=SSR/(2N−6)）；
- **Σ_ξ = (Σ_i J_iᵀ Σ_z,i⁻¹ J_i)⁻¹**；
- 板心 p_c = t + R·c（c 来自 `center_from_model_*`），J_p=[−R[c]ₓ, I₃]，
  **Σ_p = J_p Σ_ξ J_pᵀ + Σ_model**，Σ_model≈(a·z)²·u uᵀ 为尺寸系统项（a 为相对尺寸误差，如虚拟 AABB 与真实板面宽度之比）；
- 参考系 Σ_p^ref=R_ref_cam Σ_p R_ref_camᵀ，作为 KF 的 R（替换固定各向异性 R）。

要保留深度-偏航相关项的理由：板绕竖直轴偏转 ψ 时 z≈fW/(w·cosψ)，故 **∂z/∂ψ = z·tanψ**；ψ=55° 时 1° yaw 误差≈2.5% 深度（4.5 m 上 11 cm），ψ=70° 时≈2.75%/°。固定 350 mm 的 σ_depth 无法表达这种随视角/距离变化的异方差。

```text
J   = numeric_jacobian(project_points, X_model, pose)   # 8x6，refine_mesh 已是数值雅可比
Sz  = blockdiag(sx^2, sy^2) * I4
Sxi = inverse(J^T * Sz^-1 * J)                          # 6x6，特征值 clamp 防病态
Jp  = [ -R * skew(c),  I3 ]
Sp  = Jp * Sxi * Jp^T + a^2*z^2 * (u*u^T)
R_kf = R_ref_cam * Sp * R_ref_cam^T                    # 3x3 测量噪声
```

### 2.2 镜像解消除路线对比（对应必查②）

| 路线 | 机制 | 在本项目的判定 |
|---|---|---|
| 单帧重投影/似然比 | 双解 RMSE 差异 vs 噪声 | 弱：近仿射时两解 RMSE 都接近噪声底，仅作"不可分"标记（T3） |
| 重力/安装角先验（法线倾角） | 镜像解绕视线翻转，倾角先验直接排除 | **强**，已被网格精修的 20 px 常数安装约束使用；但排序里的 1 px 版太弱 |
| 已知旋转模型约束 | 旋转靶的板法线方位角可由整车模型逐帧预测 | **强且唯一可用**于旋转靶（T1），需因果预测防循环依赖 |
| 多帧运动一致性 | 邻帧姿态连续投票 | 已闭环否决（换板 0.785 s 破坏连续性，§3 第 2 条） |
| 遮挡/朝向一致性 | 背面/自遮挡剔除 | 对镜像解**无效**：翻转绕视线轴，n·(−u) 不变，两解同时"正对"或"背对" |

### 2.3 用旋转模型预测法线做正则项（可直接实现）

代价（参考系）：

min_{R,t} Σ_i ‖π(RX_i+t)−u_i‖²_{Σ_z⁻¹} + λ_n‖n(R)−n_pred‖² + λ_t‖t−t_pred‖²，
n(R)=R_ref_cam·R·e_z（模型 +z 为外法线，见 `aim.jsonl` 的 plate_normal 字段）。

- 静止/平移：n_pred 用重力/安装先验——竖直分量取 `expected_model_normal_z`（配置 −sin15°），方位角取 −u（板正对相机）；
- 旋转靶：n_pred 由 `RotationEstimate::slot_normal(t_obs, slot)` 给水平法线，再叠加同一 15° 安装倾角（符号沿用现有配置，避免改约定）；
- w_n=σ_px/σ_n（px/单位法线），λ_n=w_n²；σ_n 取 0.03–0.10 rad（由相位残差/ω 不确定度给出），等价于把当前常数 20 px 安装权重变成帧级、可解释的权重。位姿参数化在 SE(3) 上做右乘扰动，R 的正交性天然保持，无需额外正交约束。

实现落点：[refine_mesh](../../src/lesson04_runtime.cpp) 的 `Residual` 从 10 行扩到 13 行（现 8 行重投影 + 2 行常数安装约束），保留现有 LM + 数值雅可比框架，只改 `residual()` 末 3 行：

```text
r[10..12] = w_n * (n_meas - n_pred)     # n_meas = R_ref_cam * R * [0,0,1]^T
```

同时对候选排序里 `normal_prior_weight_px=1.0` 做标定（现在 1 px 太弱：镜像支的 |Δn_z| 可 >0.4，仅值 0.4 px，而双解 RMSE 差通常是亚像素量级（待实测确认）），建议在 [pose_compare](../../experiments/pose_compare/pose_compare.cpp) 里扫 1/5/10/20 看错支率。

### 2.4 单帧歧义/病态判据（伪代码）

```text
d1, d2 = rmse(sol1), rmse(sol2)                  # IPPE 双解
Lambda = 4 * (d2^2 - d1^2) / sigma_hat^2         # 4 点 SSE 差的似然比（阈值 3 待标定）
if Lambda < 3:  ambiguous = true                 # 与噪声不可分：别用 RMSE 选支
if cond(J^T*Sz^-1*J) > 1e6 or 像素跨度 < 20 px:  degenerate = true
if ambiguous or degenerate: 只出"位置+深度不可靠标记"，交给先验/coast，不更新姿态
```

病态性有两类、处置不同：**近正视**（板 yaw≈0，两解趋于重合）时 yaw 几乎不可观测、深度主要由尺度决定，应靠安装/旋转模型锁 yaw、不要用帧间 yaw 差分；**远距/小板**时投影接近仿射、双解都合法（IPPE README 的 near-affine 结论），应打"不可分"标记并让先验/coast 接管，而不是用 RMSE 硬选。近距大板（3 m、斜视 55–70°）的镜像解是可分辨的，此时单帧似然比 + 安装角先验足够。

## 3. 明确否决（不值得做）

1. **换求解器 / IPPE+SQPnP+ITERATIVE 并集**：蒙特卡洛显示距离精度三法差 <0.5%，纯迭代法错支率 29–48%，SQPnP 虽全局最优（[ECVA](https://www.ecva.net/papers/eccv_2020/papers_ECCV/html/1969_ECCV_2020_paper.php)、[repo](https://github.com/terzakig/sqpnp)），但已有网格精修兜底，闭环入口收益趋零、白付延迟。
2. **多帧镜像支解投票**（现 `pnp_joint_selection`）：已闭环 A/B 失败（旋转 59.8→57.7%、DPS 42.8→40.3），原因是换板周期 0.785 s 短于证据窗、且网格精修已消歧；除非重做成"换板复位+只用于静止靶"，否则不再投入。
3. **对偶四元数 DQ-EKF**：DQ 滤波在遮挡/丢观测下确优于 off-the-shelf PnP（[arXiv:2605.02054](https://arxiv.org/abs/2605.02054)），但本项目 10 Hz、单板 4 点、已有整车旋转模型，四元数 ESKF 已覆盖同等需求；12+ 人·时买不到可测 DPS。
4. **通用 6-DOF 位姿 + 自由姿态滤波**：4 点共面目标 yaw 与深度本质耦合，放开 6-DOF 只会把噪声灌进姿态；正确方向是"重力+安装角+旋转模型"降维（T1/T5）。
5. **用开火门控/不确定性门控"做高 DPS"**：DPS=10×P(控制)×P(无QF)×P(几何命中)×(射速/10)，门控只交换命中率与 DPS（项目审计结论）；位姿不确定性可用于门控，但必须同时给 DPS 证据，否则是伪收益。
6. **在静止项上追深度偏差收益**：近/远静止已 90–92 DPS/100%，无空间；T6 只做离线标定与证据，不改默认闭环。

## 4. 优先级

- **P0（先做，互不依赖，全部默认关）**：T3（3–4 人·时，零风险门控）→ T1（6–8，复用 refine_mesh）→ T2（8–10，与 T1 共用 Σ_ξ 实现）。
- **P1**：T4（可与 T3 合并交付）、T5（fallback，等 T1 证明 yaw 噪声是主因后再做）。
- **P2**：T6（只出离线标定报告）、T7（SE(3) 滤波，等 P0 有正收益再评估）。

验收阈值建议（满足其一才考虑默认开）：旋转 2×20 s 至少 +1 DPS，或 rotation_used +5 个点且平移/静止不退化；否则保持默认关并保留离线证据。

## 5. 三个最强开源实现/论文拆解

**① IPPE（Collins & Bartoli, IJCV 2014；[DOI](https://doi.org/10.1007/s11263-014-0725-5)、[C++ 参考实现](https://github.com/lz89/IPPE)）**：单应局部分解出两解闭式，自带 re-projection 似然比检验；关键洞察是"近仿射投影（目标小/距离远）时两解都合法，单帧重投影无法区分"。本项目 4.5–6 m 小板只有 27–36 px 宽，正落在该区间——所以保留双解是对的（OpenCV `solvePnPGeneric` 对 IPPE/SQPnP/P3P 可多解，[官方文档](https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html)），改进点只在"检验与先验权重"。

**② MLPnP（Urban et al., 2016；[arXiv](https://arxiv.org/abs/1607.08112)）**：把像素观测不确定度投到 bearing 切空间做加权 MLE，并输出位姿内部精度（协方差），平面情形单列处理。是 T2 的直接模板：先用确定的 2×2 Σ_z + 现有 `cv::projectPoints` 数值雅可比近似即可，不必引入 bearing 重参数化。

**③ WUST-RM/awakening 状态估计（开源；[文档](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md)）**：维护整车级状态（中心/速度/SO(3)/vyaw/半径/高度），由结构先验生成每块装甲板与灯条的图像预测，再用误差状态 EKF（SO(3) 右乘扰动、`inject/box_minus`、数值雅可比）做多观测联合更新。它与本项目 `rotation_model` 同构但更彻底，其"观测模型由结构生成 + 协方差注入"是 T1/T7 的工程参考；但其全状态滤波器复杂度高，不宜整体照搬。

## 参考来源（已检索/抓取）

- IPPE 参考实现与存在歧义说明：https://github.com/lz89/IPPE ；论文 DOI：https://doi.org/10.1007/s11263-014-0725-5
- OpenCV solvePnP 各方法条件与多解支持：https://docs.opencv.org/4.x/d5/d1f/calib3d_solvePnP.html
- SQPnP（全局最优、共面亦可）：https://www.ecva.net/papers/eccv_2020/papers_ECCV/html/1969_ECCV_2020_paper.php ；代码 https://github.com/terzakig/sqpnp
- EPnP（O(n) 非迭代）：https://github.com/cvlab-epfl/EPnP
- MLPnP（观测不确定度 + 内部精度）：https://arxiv.org/abs/1607.08112
- 已知竖直方向的绝对位姿闭式解：https://dl.acm.org/doi/10.5555/1965992.1966010 ；已知方向/运动解耦：https://doi.org/10.1109/TCSVT.2023.3264451
- RoboMaster 降自由度（roll/pitch 已知，只解 yaw）实践：https://github.com/robomaster-oss/rmoss_contrib/issues/13
- 平面位姿歧义与 2-branch 处理：https://github.com/lagadic/visp/discussions/1057
- WUST-RM/awakening 整车误差状态估计：https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md
- Solà 误差状态四元数滤波：https://arxiv.org/abs/1711.02508 ；micro Lie theory：https://arxiv.org/abs/1812.01537
- 对偶四元数视觉位姿滤波（遮挡/丢观测）：https://arxiv.org/abs/2605.02054
- 4 点共面构型与临界构型：https://homepages.inf.ed.ac.uk/rbf/CVonline/LOCAL_COPIES/QUAN/node8.html
- 项目内证据：`experiments/pose_compare/README.md`（IPPE/迭代/联合选解蒙特卡洛与闭环 A/B）、`docs/round13_optimization_report.md`（±0.35 m 单目深度噪声、各向异性 R）、`include/tracking_state.hpp`（41 mm 竖直偏置实测注释）、`configs/lesson05_tracking.yaml`（20/350 mm、32 mm、normal_prior_weight_px=1.0）。