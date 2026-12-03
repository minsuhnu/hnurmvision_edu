# 旋转靶估计器（rot-lab）报告

任务：提升旋转靶（权重 35）的控制覆盖率与命中率。只改 `include/rotation_model.hpp`、
`src/rotation_model.cpp`；`experiments/rot_lab/` 与本文档为离线实验/分析产物，闭环 A/B 由 lead 执行。
**基线**：simulator 5741cf3f、training d70b2bc5；opencv rotation 两个 attempt：DPS 70.04 / 67.61
（best 70.04），命中率 94.63% / 90.67%，加权总 best 81.90。数据：`/tmp/rm-base-matrix/opencv_rotation`
（只读，未改动）。

> lead 已在任务期间更新下游链路（obs 锚定 from_anchor 不再重复计 image_age、旋转专属 25 ms
> 提前量、四槽位多锚点关联默认开）。本报告数字来自冻结基线会话与**估计器级**离线复算
> （真实 C++ estimator + 录制观测），不依赖下游 from_anchor 公式；闭环 A/B 以当前 build/ 源码为准。

---

## 1. 损失归因：损失在哪、每类值多少 DPS

### 1.1 DPS 分解（逐 attempt，scored window 内）

| attempt | DPS | 命中/发射 | 控制占空 | 每控制秒 DPS | 覆盖率损失 | 命中率损失 | 距上限 91.4 |
|---|---|---|---|---|---|---|---|
| rotation_1 | 70.04 | 141/149 = 94.63% | 82.21% | 85.19 | **15.16** | **3.97** | 21.36 |
| rotation_2 | 67.61 | 136/150 = 90.67% | 81.35% | 83.11 | **15.50** | **6.96** | 23.79 |

控制占空 = `control=1` 的帧时间占比（window 内，按相邻帧间隔加权）；`control=1` 时
`shoot_request` 恒为 1（本会话），开火门控不是瓶颈：发射率 7.40/s ÷ 控制占空 0.822
= 9.00 发/控制秒 ≈ 近静止最好值 9.09/s。因此 **旋转靶最大缺口是控制占空（≈15 DPS），
第二是命中率（≈4–7 DPS）**。

### 1.2 控制中断 gap：时长直方图与归因

window 内 `control=0` 连续段（rot_1: 3.56 s / 37 段；rot_2: 3.73 s / 43 段）：

| gap 时长 | rot_1 段数 | rot_1 累计 | rot_2 段数 | rot_2 累计 |
|---|---|---|---|---|
| 0–20 ms | 7 | 0.12 s | 8 | 0.13 s |
| 20–50 ms | 7 | 0.27 s | 11 | 0.40 s |
| 50–100 ms | 6 | 0.45 s | 5 | 0.33 s |
| 100–200 ms | 14 | 1.98 s | 16 | 2.20 s |
| 200–500 ms | 3 | 0.75 s | 3 | 0.67 s |

按诊断（帧时间加权；rot_1 / rot_2，单位 DPS）：

| 归因 | rot_1 | rot_2 | 说明 |
|---|---|---|---|
| no associated detection | 4.58 | 3.46 | 换板/侧板时关联失败 |
| reacquire（association / innovation） | 2.94 | 3.86 | 重捕后 confirm + 速度重收敛 |
| observation beyond max target range | 2.60 | 2.83 | 8 m 量程外伪观测 |
| mesh observable refinement rejected | 0.64 | 0.48 | 精修失败 |
| observation_ok（有观测但 control=0） | 4.33 | 4.80 | observed=1 但 velocity_valid=0（换板/重捕后速度未收敛） |

> 最后一行说明约 4.3–4.8 DPS 的 gap 属于"速度门控"而非"没有观测"，是换板瞬间短窗
> 差分速度不可信导致（在 lesson04_runtime，不在本任务可改文件内；整车模型更连续可经
> rotation_slot 匹配/切向速度间接缩短）。

### 1.3 旋转模型覆盖率与失效原因

全会话 2717 帧：`rotation_used=73.1%`（1987）；估计器状态有效（含陈旧值）84.7%。
scored window 内（replay 复算，1:1 复现日志）：观测帧 1375，估计器有效 **88.44%**；
window 内 `rotation_used` rot_1 80.0%、rot_2 75.7%。

window 内估计器无效原因（帧数）：**lateral_outlier_run 134**（占无效帧 84%）、few_samples 7、
short_span 9、normal_span 6、phase_residual 3。全会话：lateral_outlier_run 182、
no_candidate 138、phase_residual 41、short_span 22、few_samples 14、normal_span 14、
omega_range 5。**no_candidate 全部发生在 1862.43–1865.20 s（F6 切靶前热机段），scored
window 内为 0**——用户诊断里的 "no_candidate ~89 帧" 是热机段统计，window 内主因是
lateral_outlier_run。

机理（离线复算）：被跟踪板接近侧向（±90°）时，跨板伪配对/错误关联把观测横向偏移推到
0.9 m（≈4.4R），同一坏关联连续 11–27 帧，W5 的 `max_lateral_outlier_run=10` 于是整窗拒绝
0.2–0.4 s。**不是目标真的不转，而是关联坏样本连续出现**——正是 A 项要修的。

`rotation_used=0` 但估计器有效的帧（window 内 rot_1/rot_2）：速度无效 72/71、无观测
（coast/temp_lost）78/66、无指令 6/13；估计器无效 48/78。估计器无效对控制断点的直接
贡献上限 ≈0.7–1.2 DPS，更大的价值在失效时"退化到线性外推"造成的**瞄点尾部分布**。

### 1.4 逐发命中/未命中归因（GT 板姿，hits.jsonl）

window 内 selected=2：rot_1 147 发、rot_2 148 发。命中面 kind：rot_1 Armor 139 /
Environment 6 / Body 2；rot_2 Armor 134 / Environment 8 / Body 6。

| | rot_1 | rot_2 |
|---|---|---|
| 命中弹着 \|w\| p50/p90 | 16.5 / 40.8 mm | 16.2 / 36.4 mm |
| 命中弹着 \|h\| p50/p90 | 10.1 / 24.2 mm | 9.2 / 23.2 mm |
| 未中 Environment \|w\| | 128–163 mm | 162–236 mm |
| 未中 Body \|w\| / \|h\| | 56–78 / 73–77 mm | 67–81 / 26–85 mm |
| 命中板 GT facing p5/p50 | -0.72 / 0.82 | -0.92 / 0.80 |

命中弹横向误差 p50≈16 mm（≈0.2°，板半宽 67.6 mm）→ 估计器主路径够准；丢失 DPS 来自
少量**尾部**：Environment 未中横向 13–24 cm（±90° 级板选择/相位分支错误），Body 未中
纵向 7–8 cm（俯仰/槽位高度级）。facing p5<0 说明少量弹着在侧/背向板（预测朝向与真实朝向不一致）。

决策帧 rotation_used 与命中率：rot_1 ru=1 95.1%(136/143)、ru=0 75%(3/4)；rot_2 ru=1
91.5%(129/141)、ru=0 71.4%(5/7)。方向与假设一致但样本少，且**绝大多数未中仍发生在 ru=1**，
因此命中率不能只靠覆盖率，需要压尾部瞄点误差。

### 1.5 预测误差随提前量（age + lead + flight）

图像年龄 p50/p90：rot_1 54.2/66.3 ms、rot_2 57.1/72.2 ms；`aim_lead_ms=5`、
`aim_lead_bias_ms=45`、弹道飞行 ≈190 ms → 总预测提前量 ≈0.29 s（约 33° 旋转）。
逐发统计预测水平误差与提前量无显著相关，未中集中在"需要 ±90° 级换板"的相位；另外实测
子弹速度方向与记录命令 yaw 的偏差 p95≈0.5–3.8°（云台跟随/低通残余），说明闭环命中还有
一部分是执行链路误差，不是估计器。

### 1.6 小结：每类值多少 DPS

| 类别 | rot_1 | rot_2 | 可改文件内？ |
|---|---|---|---|
| 控制占空损失（合计） | 15.16 | 15.50 | 部分（估计器无效直接贡献 ≤1.2） |
| 无关联检测 | 4.58 | 3.46 | 否（检测/关联） |
| 重捕 | 2.94 | 3.86 | 间接（更连续模型可助关联/速度） |
| 超量程伪观测 | 2.60 | 2.83 | 否（量程/检测） |
| mesh 精修拒绝 | 0.64 | 0.48 | 否 |
| 有观测但速度无效 | 4.33 | 4.80 | 间接（切向速度/槽位匹配） |
| 命中率损失（合计） | 3.97 | 6.96 | 部分（压相位/槽位尾部） |
| 距 91.4 上限合计 | 21.36 | 23.79 | |

估计器自身可控量：window 内 12–16% 的帧无效 → 提升到 ~3–4%，减少退化外推帧，从而改善
尾部瞄点与关联质量；DPS 折算由 lead 闭环确认。

---

## 2. 改进实现与离线 A/B（真实 C++ estimator）

原则：全部改动默认关闭 = 旧行为（逐字节验证：默认 env 下 replay 输出与基线 `cmp` 完全相同）；
用 env 开关 A/B，不改 `configs/`：

| 开关 | 默认 | 作用 |
|---|---|---|
| `RM_ROTATION_ROBUST_OUTLIER` | 0 | A：越界连续段按"坏关联"剔除（帧间跳变>0.15 m 且 \|横向\|>2R），不再整窗拒绝 |
| `RM_ROTATION_MAD_REFIT` | 0 | A2：截尾收敛后按残差中位数/MAD 再剔 ≤2 坏样本重拟合（RMS 需降 ≥12%） |
| `RM_ROTATION_OMEGA_STEP` | 0.5 | B1：角速度候选网格步长（rad/s） |
| `RM_ROTATION_WEIGHTED` | 0 | B2：相位 LS 按 recency 加权 |
| `RM_ROTATION_PER_SLOT` | 0 | B3：4 槽位相位偏移（和=0）+ 半径差（第二版；1.2 s 窗口内可辨识性不足） |
| `RM_ROTATION_UNSEEN_HEIGHT` | 0 | C：未见槽位高度用已见槽位均值（旧=0） |
| `RM_ROTATION_NORMAL_TILT` | 0 | C：slot_normal 叠加 15° 安装倾角（旧=纯水平） |

离线方法：把 aim.jsonl 每帧成功观测按运行时同一公式还原成 `(t, 板心, 法线)`
（`extract_observations.py`；静态会话重构误差 <1 mm），用真实 `RotationEstimator` 逐帧
喂入（`replay_rotation_env.cpp` 直接链接 `src/rotation_model.cpp`）。**先验证 replay 与
日志逐帧一致**：1961 观测帧 × 2717 aim 帧，valid/ω/槽位/样本数/失效原因 mismatch = 0。
再叠 `aim_emulator.py` 复现 latch/选板/命中点：与日志 `target_distance` 差 p50 −1 mm、
`impact_facing` 90% 帧 <0.01。

指标：window_valid% = window 内观测帧估计器有效率（覆盖率主指标）；phase_residual p50/p90；
**paired lat/ver** = 当前估计外推 0.245 s 后与下一次真实观测的横向/纵向偏差（只在与基线都
有效的同一批帧配对，不受 GT 帧变换影响）；负向保护 = near/far/translation 估计器有效率不得上升。

### 2.1 结果（opencv rotation，两个 attempt 合并的 window 观测帧）

| 配置 | window_valid | 全观测 valid | phase p50 | phase p90 | paired lat p50 | paired ver p50 | translation window_valid | static |
|---|---|---|---|---|---|---|---|---|
| base | 88.44% | 81.49% | 0.0643 | 0.0965 | 19.71 mm | 14.98 mm | 0.24% | 0 |
| **A: robust outlier** | **93.96% (+5.5pp)** | **85.93%** | 0.0647 | 0.0990 | 19.71 mm (0) | 14.98 mm (0) | 0.24% (0) | 0 |
| A + MAD refit | 94.18% | 86.13% | **0.0519 (−19%)** | **0.0855 (−11%)** | 19.92 mm (+1%) | 14.93 mm (−0.3%) | 0.48% (+1 帧) | 0 |
| B: weighted LS | 88.22% | 81.29% | 0.0657 | 0.0980 | 23.14 mm (+17%) | 14.66 mm (−2%) | 0.06% | 0 |
| B: omega step 0.1 | 88.44% | 81.49% | 同 base | 同 base | 同 base（中立） | 同 base | 0.18% | 0 |
| C: unseen height | 88.44% | 81.49% | 0.0643 | 0.0965 | 19.71 mm (0) | **14.89 mm (−0.6%)** | 0.24% | 0 |
| C: normal tilt | 88.44% | 81.49% | 0.0643 | 0.0965 | 同 base | 同 base | 0.24% | 0 |
| ABC（全开） | 93.75% | 85.77% | 0.0540 | 0.0873 | 23.30 mm（weighted 拖累） | 14.43 mm | 0.06% | 0 |

A 项后 window 内失效原因：`lateral_outlier_run 134 → 0`，替换为孤立坏段分样本剔除后少量
`few_phases_inliers 15 / lateral_span 5`，其余不变；latch 覆盖率代理（control 帧中估计器有效）：
rot_1 97.1%→98.8%、rot_2 93.3%→100%。

### 2.2 结论 / 推荐默认

- **A（robust outlier trimming）收益明确且无负向**：window 内估计器有效 88.4%→94.0%（+5.5pp），
  全观测 81.5%→85.9%；静态/平移负向保护完全不变；配对预测误差 0 退化。
- **A2（MAD refit）**：phase_residual p50 降 19%、p90 降 11%，但 translation 伪有效 +1 帧
  （0.24%→0.48%）。严格"任何指标不下降"口径下不默认开；建议 lead 单列闭环 A/B。
- **B**：weighted 使 window_valid 降 0.2pp、配对横向预测误差 +17%（recency 加权把锚点相位
  拉偏，换板段不利）；omega 网格 0.1 本会话与 0.5 等价；per-slot 在 1.2 s 窗口内与 ω 误差
  共线、可辨识性不足，无额外增量。全部默认关（已实现，可 A/B）。
- **C**：unseen height 使纵向预测 p50 14.98→14.89 mm（−0.6%，方向正确幅度小）；normal tilt
  只影响开火朝向门控，离线无收益。默认关。
- **推荐 lead A/B 默认**：仅 `RM_ROTATION_ROBUST_OUTLIER=1`；其余不设（=旧行为）。若闭环
  确认 MAD 无平移副作用，再加 `RM_ROTATION_MAD_REFIT=1`。


### 2.2.1 A+MAD 组合的闭环风险与回退条件（lead 要求）

A（robust outlier）单开是候选臂；MAD_REFIT 是可选叠加。两者组合离线结果：

| 配置 | window_valid | 全观测 valid | phase_res p50（全部 / 共同帧） | phase_res p90 | 额外有效帧 | 配对预测 lat p50 | translation window_valid |
|---|---|---|---|---|---|---|---|
| A only | 93.96% | 85.93% | 0.0647 / 0.0647 | 0.0990 | — | 19.71 mm | 0.24% |
| A + MAD | 94.18%（+0.22pp） | 86.13% | **0.0519 / 0.0518** | **0.0855** | rotation +4、translation +4 | 19.92 mm（+1%） | 0.48%（+1 帧） |

**收益的形态**：MAD 不增加覆盖率（+0.22pp 可忽略），主要价值是把 phase_residual p50 降 19%、
p90 降 11%，即"同样有效的帧，相位更收敛"。这对闭环的价值是**间接**的（更小的相位尾部 →
更少的选板/瞄点尾部错误），离线无法折算成 DPS；因此是否默认开必须由闭环 DPS 决定。

**闭环风险（按严重度）**：
1. **平移靶伪有效重新打开（最高风险，权重 25）**：A 单开时 translation 全会话仅 4/2328 帧
   估计器有效；A+MAD 增加到 8 帧。新增的 4 帧集中在 1842.37–1842.48 s（translation_2
   window 内），特征明确是伪模型：ω 在连续帧间从 -2.97 → -1.77 rad/s 跳变、samples 只有
   12–20、phase_res 0.08–0.14。若其中任意一帧落在计分 window 且速度门控放行，就会让平移靶
   用整车模型瞄点（历史实测误用整车模型时平移命中率 0–6%）。W5 的负向保护判据正是为此存在。
2. **短窗/窗口边缘"有效但偏"的估计**：rotation 新增的 4 帧有效都在窗口边缘/样本少
   （samples 15–28、ω -1.56…-1.94、phase_res 0.086–0.123），是"靠剔除 1–2 个样本才勉强过
   8° 门限"的帧。MAD 只会剔除、不会增加样本，风险不是"引入坏样本"，而是**让残差略大的
   边缘窗口以更低置信度过门限**；若这些帧恰好是换板瞬间，可能贡献 1 帧坏瞄点。
3. **历史负结果的前车之鉴**：2026-11-26 曾把 MAD 门限作为主截尾，离线有效率从 39.7% 升到
   86.3%，但闭环 rotation 命中率从 60%+ 掉到 47–37%（Environment 命中 27/29）——"有效率高
   但估计被保留样本带偏"。当前 MAD 的实现刻意保守得多（只在既有 4 轮截尾收敛之后、最多剔
   2 个、要求 RMS 至少降 12%、且异常判据为 |r−median| > max(4×1.4826×MAD, 0.045 rad)），
   不会改变首轮截尾行为；但"短窗口中被剔除的恰好是唯一能区分旋转/平移的样本"这一失效模式
   仍可能出现，因此必须闭环验证。

**回退条件（任一命中即 unset `RM_ROTATION_MAD_REFIT`；纯 env 回退，无需回代码）**：
- 平移会话：任一次 attempt 的 `rotation_used>0` 帧占比高于基线（opencv 基线 0.17–0.24%），
  或 translation best-of-two DPS 比 A-only 低 ≥1%（约 0.8 DPS）→ 立即回退；
- 静止会话（near/far）：出现任何 `rotation_used>0`（基线恒 0）→ 立即回退；
- 旋转会话：A+MAD 相对 A-only 的 best-of-two DPS 增益 <0.5 DPS，或 accuracy 不升，
  则视为"风险大于收益"，保持关闭（离线覆盖增益仅 +0.22pp，不足以单独支撑开启）；
- 旋转任一 attempt 相对 A-only 出现 DPS −1.0 或 accuracy −1.5pt 以上的回退 → 回退；
- A/B 波动提示：2×20 s 的 attempt 间 DPS 差异通常 ±1–2 DPS，边界情况（增益 0–1 DPS）
  建议重复一轮（A vs A+MAD 各 2×20 s，rotation + translation 两个会话都跑）再决定。

**推荐流程**：stage-1 只把 `RM_ROTATION_ROBUST_OUTLIER=1` 作为候选臂闭环（本任务主收益，
平移/静止离线零变化）；stage-1 通过且 translation 负向保护有余量后，再单列 stage-2
A+MAD 的 rotation×2 + translation×2 A/B 决定是否叠加。

### 2.3 风险与说明

- 离线指标是估计器/预测层面的；真实 DPS 取决于检测/关联/开火门控耦合，必须闭环 A/B。
- `lateral_outlier_run` 整窗拒绝是 W5 为保护平移靶加的；A 项保留"平滑整段越界仍整窗拒绝"
  路径（平移靶 ~7 mm/帧、|横向|≤2.4R，双重判据均不满足），实测平移/静止 rotation_used 不增加；
  闭环仍需 lead 确认平移靶 DPS 不降。
- 基线逐字节回归：默认 env 下 replay 输出与修复前完全一致（`cmp` 通过）。
- GT 板姿重建与 hits 弹道在 Bevy 坐标下自洽；但"预测点 vs GT"的绝对帧变换存在单目深度偏置
  （~8 cm）与图像时间戳滞后，故 GT 瞄点绝对指标只用于基线逐发弹着（不受该问题影响），
  A/B 主指标采用配对 GT-free 预测误差 + 覆盖率。

---

## 3. 复现步骤

    # 1) 还原每帧喂给估计器的观测（只读 bench 目录）
    python3 experiments/rot_lab/extract_observations.py /tmp/rm-base-matrix/opencv_rotation --out /tmp/rot_lab/rot
    # 2) 编译离线 replay（直接链接真实 src/rotation_model.cpp，无需 ROS）
    g++ -O2 -std=c++17 -I include -I /usr/include/eigen3 experiments/rot_lab/replay_rotation_env.cpp src/rotation_model.cpp -o /tmp/rot_lab_bin/replay_en
    # 3) 单配置复算
    /tmp/rot_lab_bin/replay_en /tmp/rot_lab/rot_obs.txt --params /tmp/rot_lab/rot_params.txt --out /tmp/rot_lab/rot_est.csv
    # 4) A/B 矩阵（含静态/平移负向保护）
    python3 experiments/rot_lab/ab_rotation.py --bin /tmp/rot_lab_bin/replay_en --configs experiments/rot_lab/ab_configs.json --out /tmp/rot_lab/ab.json
    # 5) 第 1 节归因数字
    python3 experiments/rot_lab/attrib_rotation.py /tmp/rm-base-matrix/opencv_rotation --out /tmp/rot_lab/attrib_rotation.json --replay-csv /tmp/rot_lab/rot_est.csv

文件清单：
- `include/rotation_model.hpp`、`src/rotation_model.cpp`：A/A2/B1/B2/B3/C 实现（默认关）。
- `experiments/rot_lab/extract_observations.py`：aim.jsonl → 精确观测量。
- `experiments/rot_lab/replay_rotation_env.cpp`：真实 C++ estimator 逐帧 replay/预测查询。
- `experiments/rot_lab/aim_emulator.py`：运行时 latch/选板/lesson05 命中点的离线复现。
- `experiments/rot_lab/attrib_rotation.py`：第 1 节归因（gap/DPS/rotation 覆盖率/逐发）。
- `experiments/rot_lab/ab_rotation.py` + `ab_configs.json`：A/B 矩阵与负向保护。
- 原始数据：`/tmp/rot_lab/*.json`（attrib_rotation.json、ab_final2.json）。

注：本会话 shell 没有 ROS2/ament 环境，`cmake -S . -B build-rot-lab` 在
`find_package(ament_cmake)` 处失败（lead 的 build/ 在 source 过 ROS 环境的 shell 配置）；
我的两个源文件用 `g++ -Wall -Wextra` 单独编译通过（replay 工具即链接 rotation_model.cpp），
在 lead 的 build 环境里 `--target training` 可直接编译。
