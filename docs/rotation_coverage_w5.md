# W5 旋转靶模型覆盖率与控制连续性提升（2026-11-27，wt/rotation）

仓库：/home/minsu/RM/hnurmvision_edu（RoboMaster 自瞄教学），分支 `round23-fixes` HEAD 93dd382
工作区：`/tmp/wt-rotation`（分支 `wt/rotation`）。本报告只做编译/单测/离线日志复算，未运行仿真器。

## 0. 一句话结论

旋转项 `rotation_used` 只有 43–50% 的根因**不是样本不足/重捕丢历史**，而是
**观测流被 8–15 m 远物错误关联等坏观测污染，且 bad 观测把参考方向 los 拉偏 ~1.8°
（4.5 m 上约 14 cm 横向偏置），使相位拟合 RMS 冲到 0.17–0.21 rad，被 8° 门限整窗
拒绝**。按"水平距离一致性"先剔除坏观测再算 los/相位（不改任何拟合假设与门限），
离线复算 rotation_used 覆盖从 **45–58% 提到 73–84%（stage-1）/82–86%（stage-2）**；
平移靶 rotation_used 反而由 0–2.5% 降到 0–1.1%，静止靶保持 0。latch 250→450 ms
再补 4–8% 的控制连续性。全部改动默认关闭（=旧行为），YAML/env 可回退。

## 1. 数据与方法

- 原始日志：`/home/minsu/RM/r62_rot, r59_rot, r56_rot, r52_rot, r49_rot, r47_rot`
  （2026-11-26 验收会话，opencv 线，4.5 m / 2 rad/s，每个 run 一个进程 ~2 attempts）；
  负向保护：`r56_trans, r49_trans, r42_trans, r54_trans, r58_trans`、`r62_static, r58_static`。
- aim.jsonl 每帧一条：`phase / control / observed / reacquired / rotation_used / rotation`
  （`rotation` 是 `RotationEstimator::debug_string()`：有效给出 ω/横向跨度/槽位/样本数，
  无效给出 `-`/样本数/原因）、`position`、`plate_normal`。
- 工具链（全部离线，无仿真器）：
  1) Python 复刻 estimate() 做 **逐门 instrumentation**（区分"真因"与日志里的粘滞原因）；
  2) C++ 复用仓库自带 `experiments/round13/replay_rotation.cpp`（本轮加 `--depth-dev`、
     `--lateral-ratio`、`--outlier-run`、`--max-gap`、`--valid-csv`），把 aim.jsonl 的
     `(t,板心,法线)` 按生产参数逐帧喂入**真实 RotationEstimator** 复算；
  3) 用 `--valid-csv` 逐步统计有效帧与 250/450 ms latch 覆盖。
- 保真度校验（baseline 复算 total(latch250) vs 日志 rotation_used，观测帧口径）：
  r62 51.6 vs 47.6、r59 47.8 vs 42.1、r56 58.2 vs 48.8、r52 45.4 vs 40.8、
  r49 46.5 vs 42.3、r47 47.8 vs 42.8 —— 复算系统性高 4–9 pt（复算只喂观测帧、
  不含运行时丢失/coast 细节），但足够做同口径相对比较。

## 2. 卡点证据：到底卡在哪个门

### 2.1 不是样本不足，也不是重捕丢历史

- 6 个会话 invalid 帧 98.5% 已经满足 `samples>=8` 且 `span>=350 ms`，真正在"拟合阶段"
  失败；`short_span/few_samples` 只占 ~1.5%。
- latch 250 ms 覆盖无效观测帧的 13–17%；提到 450 ms 多覆盖 4–8 pt。这一项是**次要**
  但确定的连续性收益（重捕/坏观测间隙 0.2–0.4 s）。

### 2.2 真正失败的门（Python instrumentation，旧实现逐帧真因）

| 原因 | r62 | r59 | r56 | r52 | r49 | r47 | 含义 |
|---|---:|---:|---:|---:|---:|---:|---|
| phase_residual | 1045 | 1056 | 843 | 932 | 939 | 925 | 相位直线拟合 RMS > 8°，整窗拒绝 |
| lateral_amplitude | 439 | 442 | 344 | 509 | 429 | 451 | 窗口内出现 \|横向\| > 1.25R 的观测 |
| no_candidate | 291 | 258 | 377 | 397 | 442 | 461 | 角速度网格搜索无自洽分支 |
| omega_range | 92 | 75 | 62 | 46 | 88 | 74 | 拟合 ω 越界 |
| short span / 样本不足 | 21 | 19 | 18 | 20 | 19 | 20 | 1.5% |

**phase_residual 占 50–55%，是第一卡点**；失败窗口的 `max|lateral|/R` p50 = 5.4
（即板心横向偏 1.1 m，远超物理半径 R=0.21 m），说明窗口里混进了**物理上不可能的观测**。

### 2.3 坏观测来源与"为什么整窗被拒"

- aim.jsonl 4.5 m 旋转靶上 153/3053 帧（5.0%）的 `position` 距离 8–15 m：PnP 角点宽度
  只有 ~9 px（正常 ~37 px），是仿真场地灯具/围挡/其它机器人被配成"装甲板"的**错误关联**
  （样例：`{"frame":316,"position":[0.679,-14.927,3.409],"corners":[[677,245]...],"diagnostic":"reacquire:association"}`），
  另有跨板伪配对。这些帧的 `plate_normal` 也朝 -y，肉眼上与目标观测同向，tracker 会接受。
- 机制一：相位公式 `phi = asin(clip(delta*d0/R))`，坏观测横向偏移 2–17R 时 **asin 截断成 ±90°**，
  再被 π/2 分支展开"吸附"到拟合直线上附近，4 轮 trim 洗不掉 → 整窗 RMS 0.17–0.21 rad。
- 机制二（本轮新发现，决定性）：参考方向 los 由**全部样本**的方位圆周均值给出。
  即使只有 5–10% 坏观测，也能把 los 拉偏 ~1.8°；4.5 m 上就是 14 cm 的横向偏置，
  把所有正常样本的 `lateral` 抬到接近 ±R，asin 大批截断 → RMS 爆掉。
  **只按"沿视线深度"事后剔除坏样本不够（los 已被污染）**：离线对照，先算 los 后过滤
  只回收 +8–11 pt；改成"先按水平距离中位值剔除、再算 los"后同样参数回收 +27 pt。

### 2.4 历史方案复核（与 Round 20 的关系）

- "单灯条弱观测维持整车状态"：本次证据显示不需要——观测率 94.5–95%，覆盖缺口在
  "有观测但被坏观测带崩"，优先修输入一致性收益更大、风险更低。
- "重捕不清 history / confirm_frames 2→1"：历史已因闭环退化回退；本次复算也表明
  重捕损失主要是 latch 时长（0.2–0.4 s），不是确认帧。
- "估计器截尾/剔除坏样本"（Round 20 方向）：本轮把它做成**可回退的物理一致性预筛**
  （距离 + 圆内 + 越界连续性），并用 C++ 真实估计器离线验证平移/静止负向保护。

## 3. 改动（全部默认关闭 = 旧行为；YAML + env 双开关）

| 文件:行 | 内容 |
|---|---|
| include/rotation_model.hpp:73,78,82,87 | 新增 `max_depth_deviation_m`（水平距离一致性门控，0=关）、`phase_max_lateral_ratio`（圆内一致性预筛，0=关）、`max_lateral_outlier_run`（连续越界帧上限，0=关）、`latch_s`（默认 0.25=旧值） |
| src/rotation_model.cpp:116-129 | 诊断修复：`last_reason_` 每帧重置，早退路径（few_samples/short_span/...）写入原因，A/B 才能按真因归因（只改日志，不改控制） |
| src/rotation_model.cpp:130-176 | **1a 距离一致性预筛**（可选）：按 `|p_xy|` 对窗口中位值 ±N m 过滤样本，**再**算 los/相位。这是主收益项 |
| src/rotation_model.cpp:221-268 | **2b 圆内一致性预筛**（可选）：只保留 `|横向|<=ratio*R` 的观测送进拟合；`max_lateral_outlier_run` 用"连续越界帧数"拒绝平移靶的小圆弧段。随后的 ω 网格搜索、4 轮 trim、相位/法线跨度/幅值门限**完全沿用旧实现** |
| src/lesson04_runtime.cpp:26-34 | `environment_double()`：env 优先于 YAML 的 A/B 开关（沿用仓库 RM_TARGET_FILTER 风格） |
| src/lesson04_runtime.cpp:396-414 | 新键加载 + env 覆盖：`max_gap_ms / max_depth_deviation_mm / phase_max_lateral_ratio / max_lateral_outlier_run / latch_ms`；`RM_ROTATION_MAX_DEPTH_DEV_M / RM_ROTATION_PHASE_MAX_LATERAL_RATIO / RM_ROTATION_MAX_LATERAL_OUTLIER_RUN / RM_ROTATION_LATCH_MS` |
| src/lesson04_runtime.cpp:421-432 | 参数合法性校验（含上界，防止现场误配把模型放坏） |
| src/lesson04_runtime.cpp:631-641 | 启动打印全部生效参数（A/B 现场核对用） |
| src/lesson04_runtime.cpp:1082-1092 | latch 硬编码 250 ms → `rotation.latch_s`（默认 0.25，行为不变） |
| configs/lesson05_tracking.yaml:179-196 | 4 个新键默认=旧行为 + A/B 候选值注释 + 离线复算结论 |
| configs/lesson05_tracking_rotation_cov.yaml（新文件） | A/B candidate 配置：`max_depth_deviation_mm:1000, phase_max_lateral_ratio:1.05, max_lateral_outlier_run:10, latch_ms:450`（与主 yaml 仅差这 4 键） |
| test/rotation_model_test.cpp:210-281 | 新增 4 组回归：①15% 8–15 m 远物污染下距离门控必须恢复覆盖且预测 <3.5 cm；②0.5 m 正弦平移靶在全部 W5 门控打开时仍必须 invalid（负向保护）；③默认参数=旧行为；④诊断原因非空 |
| experiments/round13/replay_rotation.cpp:26-40 | 复算工具加 `--max-gap/--depth-dev/--lateral-ratio/--outlier-run/--latch/--valid-csv`（离线 A/B 归因工具，不影响生产） |

## 4. 离线复算结果（C++ 真实估计器，观测帧口径）

覆盖 = 估计器有效帧 + latch 外推覆盖；"latch450"即运行时候选配置。

### 4.1 旋转靶（6 个验收会话，4.5 m / 2 rad/s）

| 会话 | 基线 valid / total(250) | stage-1 depth1.0m valid / total(450) | stage-2 +圆内/连续性 valid / total(450) |
|---|---:|---:|---:|
| r62_rot | 35.1% / 51.6% | 62.8% / **79.5%** | 79.6% / **86.1%** |
| r59_rot | 30.0% / 47.8% | 57.5% / **74.8%** | 73.9% / **82.4%** |
| r56_rot | 41.5% / 58.2% | 73.4% / **84.2%** | 82.4% / **87.9%** |
| r52_rot | 32.1% / 45.4% | 56.6% / **72.9%** | 73.6% / **84.9%** |
| r49_rot | 32.9% / 46.5% | 59.5% / **75.7%** | 71.9% / **81.6%** |
| r47_rot | 32.7% / 47.8% | 63.4% / **77.1%** | 75.6% / **83.9%** |

- stage-1 平均覆盖 45–58% → **73–84%**（+24～27 pt）；stage-2 → **82–86%**（+30 pt 左右）。
- 质量校验：新增有效帧的 \|ω\| 与基线同分布（中位 2.00–2.01 rad/s，p10/p90 1.89/2.10；
  \|ω\|∈[1.9,2.1] 占比 77–84% vs 基线 76–83%），不是靠放宽伪模型换覆盖率。

### 4.2 平移/静止负向保护（历史审计：平移误用整车模型命中 0–6%）

| 会话 | 基线 valid / total(450) | stage-1 valid / total(450) | stage-2 valid / total(450) |
|---|---:|---:|---:|
| r56_trans | 0.3% / 2.5% | **0.0% / 0.0%** | **0.0% / 1.1%** |
| r49_trans | 0.0% / 0.0% | 0.0% / 0.0% | 0.0% / 0.0% |
| r42_trans | 0.0% / 0.0% | 0.0% / 0.0% | 0.0% / 0.0% |
| r54_trans | 0.0% / 0.0% | 0.0% / 0.0% | 0.0% / 0.0% |
| r58_trans | 0.3% / 1.9% | **0.0% / 0.0%** | **0.0% / 0.0%** |
| r62_static / r58_static | 0.0% / 0.0% | 0.0% / 0.0% | 0.0% / 0.0% |

负向保护不但没有变差，反而更好（基线在平移靶上本有 1.8–2.5% 的"valid+latch"伪覆盖，
新门控把它压到 0–1.1%）。原因：平移靶的越界观测是**连续几十帧**的，被
`max_lateral_outlier_run` 整窗拒绝；而旋转靶的越界是孤立坏帧。

## 4.3 与 round23-fixes 的 W2 量程门控的关系（重要，A/B 预期以此为准）

本补丁 rebase 到 round23-fixes（8285341）后，上游 W2（2d6602d）已把 `max_target_range_m=8.0` 接到观测入口（src/lesson04_runtime.cpp:1002-1008）：>8 m 的
假观测不再进入跟踪/估计器。我的离线日志是**旧二进制（round12-delivery，无该门控）**采的，
因此上面 4.1 的 45–58%→82–86% 是"无 W2"口径。为了给出**在 round23-fixes 上的增量**，
把复算输入模拟 W2 门控（先剔除 >8 m 观测）后重跑：

| 会话 | 基线 total(450) | 候选全 4 键 total(450) | 增量 |
|---|---:|---:|---:|
| r62_rot | 78.7% | 85.5% | +6.8 pt |
| r59_rot | 72.6% | 81.2% | +8.6 pt |
| r56_rot | 82.8% | 85.9% | +3.1 pt |
| r52_rot | 69.2% | 83.4% | +14.2 pt |
| r49_rot | 71.9% | 80.6% | +8.7 pt |
| r47_rot | 73.4% | 80.8% | +7.4 pt |

要点：
- 只开距离一致性门控（max_depth_deviation_mm）在 W2 之后只剩 **0–2 pt** 增量（与量程
  门控功能重叠，作为防御纵深保留）；
- **主增量来自圆内一致性 + 越界连续性（phase_max_lateral_ratio / max_lateral_outlier_run）**：
  W2 挡掉 >8 m，但 6–8 m 伪观测（每会话 7–47 帧）、跨板伪配对、坏 PnP 支解（横向 2–17R）
  仍会污染窗口；
- 平移/静止负向保护在 W2 口径下同样成立（平移靶距离 4.1–4.2 m < 8 m，不受 W2 影响；
  候选把伪 valid 由 0.3% 压到 0%）。

## 5. 风险与回滚

| 风险 | 说明 | 回退 |
|---|---|---|
| 默认行为改变 | 新键默认 0/250 ms，**不配置=旧行为**，代码路径逐分支等价 | 无需回退 |
| 现场需 A/B 才生效 | 评分必须开启变化项才有效果 | 用 `configs/lesson05_tracking_rotation_cov.yaml` 或 env |
| 平移误用整车模型 | 离线 5 平移 + 2 静止会话 0 误判；闭环仍需负向保护 A/B | `RM_ROTATION_MAX_DEPTH_DEV_M=0 RM_ROTATION_PHASE_MAX_LATERAL_RATIO=0 RM_ROTATION_MAX_LATERAL_OUTLIER_RUN=0 RM_ROTATION_LATCH_MS=250` |
| 切场景残留 latch | latch 450 ms 仅在"本帧有观测但估计器未通过"时生效，真丢目标仍走短 coast | `RM_ROTATION_LATCH_MS=250`（单项回退） |
| 距离门控阈值 | 1000 mm 按 4.5 m 会话调；其它距离（3/6 m）PnP 深度噪声不同，过紧会少收样本、过松会少剔除 | env/YAML 调 800–1500 mm |
| 诊断日志变化 | rotation 字段原因文字变化（控制不变） | 无需回退 |
| 未做的验证 | 未跑闭环（按规程禁止），未做逐发 QF 分层归因复核 | 主控 A/B |

## 6. 建议 A/B 方案（2 会话 × 2 attempts，opencv 线）

**会话与协议**（与验收/主控统一）：
- rotation：`--scenes rotation --sim-set training.targets_x=-6.5 --sim-set training.rotation_speed=2.0 --seconds 20 --attempts 2`，跑 **2 个独立会话**（每个会话内 baseline/candidate 各 2 attempts，同会话串行、中间清分）；
- translation（负向保护）：`--scenes translation --sim-set training.targets_x=-6.5 --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265`，2×20 s；
- baseline = `configs/lesson05_tracking.yaml`；candidate = `configs/lesson05_tracking_rotation_cov.yaml`（stage-2）；若平移出现退化，把 candidate 降为 stage-1（只开 `max_depth_deviation_mm:1000 + latch_ms:450`）。

**判据（全部多指标，QF 分层）**：
1. rotation `rotation_used` 覆盖率（观测帧/控制帧两个口径）≥ +15 pt 视为机制生效（预期 +25～30 pt）；
2. rotation 控制率 ≥ 基线（预期 +2～5 pt）、`reacquired` 次数不高于基线；
3. **非 QF 几何命中率不得下降**（逐发：Armor/(Armor+Body+Env)，QF 单列；这是硬门槛）；
4. 面板 DPS 允许 ±1σ（QF 抽签方差），但 2 会话×2 attempts 均值不得低于基线；
5. translation 负向保护：`rotation_used` 帧数不得高于基线；Body+Env 占比、非 QF 几何命中率、DPS 均不得下降（任一项退化即回退 stage-2→stage-1 或整体关闭）；
6. 回退动作：改 candidate yaml 4 个键回旧值 / 取消 env，无需回滚代码。

**预期指标**（基于离线复算，闭环会因 QF 抽签与链路噪声打折）：
在 round23-fixes 且开启 W2 量程门控后：rotation_used 覆盖率再 +4～7 pt（离线复算 63–79%→81–86%，闭环会打折），
控制率相应 +1～3 pt；非 QF 几何命中保持 95–100%（模型生效时）；
按验收报告 DPS 拆解（DPS=10×10×控制率×射速利用率×(1−QF)×几何命中）估算 +3～6 DPS。

## 7. 未完成/不确定项

1. 未跑闭环 A/B（按团队规程禁止），以上覆盖率/质量为离线复算预期，最终以主控 A/B 为准；
2. stage-2 的圆内+连续性门控离线负向保护 0 误判，但闭环仍建议先跑 translation 负向保护再跑 rotation；
3. 验收报告 C3 的 `max_target_range_m` 已由上游 W2（round23-fixes 2d6602d）接到观测入口
   （src/lesson04_runtime.cpp:1002-1008），本补丁与之互补：W2 在上游挡掉 >8 m 假观测，本补丁
   在估计器输入端再清洗 6–8 m 伪观测/跨板伪配对/坏 PnP 支解，且不改关联与控制逻辑；
   注意现场若把 `max_target_range_m` 调到 <4.6 m 会切断旋转靶本体观测，需保持 ≥6；
   （验收报告已有该口径结论：模型生效 95–100%、未生效 61–71%）。
