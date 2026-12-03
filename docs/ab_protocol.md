# A/B 非回归评测协议（配对 A/B，baseline vs candidate）

> 适用对象：[experiments/ab_eval.py](../experiments/ab_eval.py) 的判定口径、样本量与执行规范。
> 目的：在同一场景、同一仿真器/配置与同一 bench 口径下，判断 candidate（二进制 / tracking YAML /
> 进程环境 / 仿真器二进制）相对 baseline 是否**非回归**，最终只落一行 `VERDICT=PASS` 或
> `VERDICT=REGRESS`。
> 边界：本协议只测量，不修改被测代码/配置/计分物理；计分窗口内禁止任何人工干预与 GT 在线控制
> （与 2026-11-27 验收铁律一致，见 [final_acceptance_report_20261127.md](final_acceptance_report_20261127.md) §2）。

## 0. 快速开始

```bash
# 1) 双臂 JSON 文件（推荐；每臂 = name/binary/tracking/env/sim_binary）
cat > /tmp/ab_arms.json <<'JSON'
{"arms": [
  {"name": "baseline",  "binary": "/tmp/training_baseline",
   "tracking": "configs/lesson05_tracking.yaml", "env": {},
   "sim_binary": "simulation/simulator/target/release/daedalus", "note": "f03332a"},
  {"name": "candidate", "binary": "build/training",
   "tracking": "configs/lesson05_tracking.yaml", "env": {},
   "sim_binary": "simulation/simulator/target/release/daedalus", "note": "HEAD"}
]}
JSON

python3 experiments/ab_eval.py --out /tmp/ab_20261201_opencv_far \
    --mode opencv --phase far --rounds 3 --seconds 20 \
    --arms /tmp/ab_arms.json --gpu-guard --gpu-min-free-mb 1500

# 2) 内联臂：candidate 只改 env（同二进制同配置）
python3 experiments/ab_eval.py --out /tmp/ab_20261201_opencv_trans \
    --mode opencv --phase translation \
    --arm base=binary:/tmp/training_baseline,tracking:configs/lesson05_tracking.yaml \
    --arm cand=binary:build/training,tracking:configs/lesson05_tracking.yaml,env:RM_HISTORY_MS=2600

# 3) 只打印将执行的命令，不启动 bench/仿真器
python3 experiments/ab_eval.py ... --dry-run
```

一次调用只评测**一个 mode × 一个 phase（或一个 --scene）**；官方四项需要 4 次调用（每项一个
`--phase`）。四项链式非回归的总体结论 = 四项全部 `PASS`（本工具不把四项合成加权分，见 §1.5）。

## 1. 评测口径（与官方四项一致）

### 1.1 四项定义（phase -> bench 参数，必须与验收脚本逐字一致）

映射来源：[scripts/run_final_acceptance_20261127.sh](../scripts/run_final_acceptance_20261127.sh) 第 210-221 行。

| phase | bench scenes | sim-set | 名义距离 | 官方权重 | 计分窗口 |
|---|---|---|---:|---:|---:|
| near | static | `training.targets_x=-8.0` | 3.0 m | 20 | 20 s |
| far | static | `training.targets_x=-5.0` | 6.0 m | 20 | 20 s |
| translation | translation | `training.targets_x=-6.5`、`training.translation_amplitude=0.5`、`training.translation_period=3.14159265` | 4.5 m | 25 | 20 s |
| rotation | rotation | `training.targets_x=-6.5`、`training.rotation_speed=2.0` | 4.5 m | 35 | 20 s |

- 距离口径：名义距离 = `targets_x - observer.x` = `targets_x + 11.0`
  （observer=(-11,0.01,0)，[environment_matrix.md](environment_matrix.md):14）。
- 官方单项最小口径：**每项 2 attempts × 20 s 取高**（best-of-2），权重 20/20/25/35；
  正式分还需"同场 P90 归一化"，A/B 非回归只比较原始 DPS（见 [final_acceptance_report_20261127.md](final_acceptance_report_20261127.md) §2/§3）。
- `--scene static|translation|rotation` 是**非官方口径**：只选 bench 场景、使用仿真器默认场景参数
  （默认 3 m、平移周期 4.0，与官方 4.5 m/周期 π 不同）；仅用于教学场景/负向检查，不用于官方非回归结论。
  需要自定义距离时用 `--scene ... --targets-x ...`；`--sim-set` 只应追加场景参数，**不要改写官方映射键**，
  否则工具会把 `mapping_exact=false` 并告警。

### 1.2 单次计分与 attempt 有效性

每次 bench attempt 的权威数据来自计分面板 F9 导出（`run_summary.json` 的 `scores` 与
`<scene>_<attempt>_scores.json`，见 [bench.py](../experiments/bench.py):629-705、751-784）：

- **DPS** = 有效伤害 / `test_seconds`（`damage_per_hit=10.0`，未命中/QueryFailure 不计伤害）；
- **命中率** = `hits / shots`；**发射数** = `shots`；
- 面板导出的 `targets` 只允许本次 scene 槽位有 `test_seconds>0`（其余两槽必须为 0，防槽位串扰）。

本工具把 attempt 判为**有效**需同时满足（与 bench 内部校验同一口径）：

1. `status == "ok"`，且所在 session 的 `run_summary.ok == true`、`attempts_ok == attempts_total == --attempts`；
2. `dps`、`shots`、`hits`、`test_seconds` 齐全且有限；`test_seconds` 在
   `[max(1.0, seconds-2.0), seconds+2.5]` 内（与 bench 的窗口校验一致）；
3. `hits <= shots`、`off_target <= shots`、命中率与 `hits/shots` 一致（±1 pt）；
4. bench 记录的 `scored_ok` 与 `other_slots_clean` 不为 false（即窗口实际跑满、其它槽位干净）；
5. panel 导出失败（`dps` 缺失）的 attempt 视为无效——即使 bench 允许从 `hits.jsonl` 离线复算，
   A/B 判定不使用未落到面板/计分 JSON 的数；这类 attempt 必须重跑，不能拿来判 PASS。

`run_summary.json` 的 `training_restarts`、`process_returns`、`failures` 会原样写入证据 JSON，
用于区分"分数低"与"进程崩溃/无效 attempt"。

### 1.3 本工具如何复用 bench / run.sh

每个 session 就是一次官方闭环调用，工具内部执行（与验收脚本同构）：

```bash
cd <仓库根>
bash experiments/run.sh \
  --out OUT/runs/rNN/<arm>/<phase> \
  --detector opencv|hybrid --seconds 20 --attempts 2 --attempt-retries 1 \
  --lock --record \
  --binary <arm.binary> --tracking <arm.tracking> \
  --sim-yaml configs/simulation.yaml --sim <arm.sim_binary> \
  --scenes <scene> --sim-set <...> \
  [--weights ...] [--pose-python ...] \
  [--env KEY=VALUE ...]
```

- `experiments/run.sh` 负责 ROS 2（humble）与 `simulation/install_interfaces`、`LD_LIBRARY_PATH`
  等环境设置（[run.sh](../experiments/run.sh)），与验收脚本调用方式一致；
- 每臂的 `env` 通过 bench 的 `--env` 注入（bench 会先过滤父进程的 `RM_*`/`DAEDALUS_*`/`TRAINING_*`，
  所以不能靠外层 `export` 传参，必须走 `--env`）；
- `--lock` **强制开启**（工具不提供关闭开关）：bench 用全局 flock `/tmp/rm_closedloop.lock`
  串行化闭环会话，避免 X11/GPU 争抢；工具自身另持 `/tmp/rm_ab_eval.lock` 防止两个 A/B 评测器并发；
- `--record` 默认开启（官方验收同款），可用 `--no-record` 关闭；注意录屏本身占用 X11/CPU，
  两臂同口径时对 Δ 影响可忽略，但正式证据建议保持开启。

### 1.4 配对与交替顺序（A,B,B,A...）

- 每个 round 内每臂跑一次 session（session 内含 `--attempts` 个 20 s 窗口）；
- 相邻 round 的臂顺序**交错排列**：2 臂时 R1=A,B；R2=B,A（即 A,B,B,A）；3 臂时
  R1=A,B,C；R2=C,B,A；一般第奇数 round 按臂定义顺序、第偶数 round 逆序；
- 目的：抵消随时间缓慢漂移的会话因素（窗口焦点、GPU 温度/功耗状态、场景抽签、后台负载），
  让两臂在时间轴上交替出现，而不是"先跑完 A 再跑完 B"；
- 每 round 的配对差值（candidate round best/mean − baseline round best/mean）会写入
  JSON/Markdown，便于识别"某一次 session 抽签异常"（历史例子：远静止 74.06 vs 90.97，
  见 [final_acceptance_report_20261127.md](final_acceptance_report_20261127.md) §4.7a/§7.1）。

### 1.5 与"官方四项加权分"的关系

- 官方四项加权分（20/20/25/35，best-of-2）由验收脚本/报告计算；本工具**不**计算加权总分，
  只对单项做非回归判定；
- 四项链式非回归 = 分别对 4 个 phase 各跑一次本工具，且 4 次都 `VERDICT=PASS`；
  若某一次 `REGRESS`，则整体不通过（不允许"用其他项的提升抵消某项回退"）；
- 本工具测出的 raw DPS 不与历史报告数字直接比较：A/B 两臂必须在同一批 session 内成对测出
  （本工具自动做到），禁止把存储的历史分数当 baseline。

## 2. 最小样本量（每项、每臂）

| 项 | 官方最低（每臂） | 本工具默认（rounds=2） | 建议值 | 依据 |
|---|---:|---:|---:|---|
| near | 2 × 20 s | 2 round × 2 attempt = 4 次 | 2 round（4 次） | 历史极差 0.5 DPS，4 次足够 |
| far | 2 × 20 s | 4 次 | **3 round（6 次）** | 历史极差可达 16.9 DPS，2 次取高无法稳健判定 |
| translation | 2 × 20 s | 4 次 | **3 round（6 次）** | 历史极差 5.5-9.9 DPS |
| rotation | 2 × 20 s | 4 次 | **3 round（6 次）** | 历史极差 6.5 DPS；仿真器命中判定修复后需重测 |

- "attempts 次数"指每臂累计的有效 20 s 计分窗口数；每个 round 每臂占 1 个 session
  （session 内跑 `--attempts` 个窗口），所以 2 round × 2 attempt = 4 次窗口 = 2 个 session/臂。
- 最低要求是**两臂都拿满**上述次数且全部 attempt 有效；缺任何一次都判 `REGRESS`（证据不足不可放行）。
- 若判定结果落在阈值边缘（例如 Δmean 在 -1.5±0.5 内、且每 round 的 Δmean 摆动 >2 DPS），
  应把 `--rounds` 增加到 3-4 后**用新的输出目录整批评测**，不要拼接/复用旧的半批数据。
- 时间预算（单机、串行、`--record`）：每个 session 约 60-110 s（启动 + 2 个 20 s 窗口 + F9/录屏/关闭）。
  默认 2 臂 × 2 round = 4 session ≈ 5-8 min/项；far/translation/rotation 用 3 round 时约 8-12 min/项；
  四个 phase 两条策略全跑约 1-1.5 h。时间预算必须留足，**不要压缩 attempts 或并行跑**。

## 3. 噪声阈值依据

### 3.1 历史单发波动（同二进制/同配置，单次 session 或 attempt 间极差）

| 项 | 历史极差（DPS） | 主要来源 |
|---|---:|---|
| near（静止 3 m） | 0.5 | 近静止上限被射频 10 Hz 量化（约 90-92），两次差异通常 <1（[final_acceptance_report_20261127.md](final_acceptance_report_20261127.md) §3.1：91.41 -> 90.89，-0.52 属噪声内） |
| far（静止 6 m） | 16.9 | 6 m 小板检测/跟踪抽签 + 偶发弱 attempt（74.06 vs 90.97，[final_acceptance_report_20261127.md](final_acceptance_report_20261127.md) §4.7a/§7.1）；11-26 远静止 hybrid 两次 77.98/65.06（[final_acceptance_report_20261126.md](final_acceptance_report_20261126.md):229；环境总览 [environment_matrix.md](environment_matrix.md):317） |
| translation（4.5 m 平移） | 5.5-9.9 | session 间 4-7 pp 命中率波动（[environment_matrix.md](environment_matrix.md):317）；历史 A/B 平移单次 78.97/83.36、87.99/81.43（[fix_ab_results_20261127.md](fix_ab_results_20261127.md) §8b）；3 m 平移 DPS 70-80 区间（[part2a_optimization_report.md](part2a_optimization_report.md):15） |
| rotation（4.5 m 旋转） | 6.5 | 旋转是方差最大项：同二进制同配置 4.5 m 单次 42.22/48.18（[final_acceptance_report_20261127.md](final_acceptance_report_20261127.md) §3）、W5 主/候选 42.98 vs 49.91（[fix_ab_results_20261127.md](fix_ab_results_20261127.md) §5）；3 m 旋转同配置极差 16.9-25.3（[part2a_optimization_report.md](part2a_optimization_report.md):96,174） |

注：旋转历史的 16.9-25.3 与 QF（swept QueryFailure）抽签相关；2026-11-27 已定位并修复仿真器命中判定
bug（[simulator_hit_detection_fix.md](simulator_hit_detection_fix.md)），**修复前后的旋转分数不可混表**。
任何仿真器/物理/计分改动之后，应先用 2-3 个 session 重测本项极差，再决定是否沿用下表阈值。

### 3.2 阈值默认值（1.5 / 1.0 DPS）的来历

- 默认 `--max-mean-drop 1.5`、`--max-best-drop 1.0`，与 2026-11-27 整改 A/B 的统一判据一致
  （[fix_ab_results_20261127.md](fix_ab_results_20261127.md) §1：mean 不低于基线 -1.5，best 按项另定；
  静止/平移 mean 门槛 -1.5，旋转按 2 session 均值 + 非 QF 指标综合判断）；
- 这两个数是**非回归 guard band**，不是显著性阈值。用极差 R ≈ 4σ 的粗略换算，
  单臂 n 次窗口的均值标准误 SE ≈ R/(4√n)，默认门限 -1.5 相对各噪声的强度为：

| 项 | R（DPS） | σ≈R/4 | n=4 时 SE(mean) | 1.5 / SE（n=4） | n=6 时 SE |
|---|---:|---:|---:|---:|---:|
| near | 0.5 | 0.13 | 0.06 | 23.6 | 0.05 |
| far | 16.9 | 4.23 | 2.11 | 0.71 | 1.72 |
| translation | 9.9 | 2.48 | 1.24 | 1.21 | 1.01 |
| rotation | 6.5 | 1.63 | 0.81 | 1.84 | 0.67 |

  含义：near 的 1.5 DPS 门槛远宽于噪声（能抓住明确回退）；far 在 n=4 时门限比噪声 SE 还小，
  真实零差异也有约 20-25% 概率因抽签触发 `REGRESS`（粗略独立抽样估计）；translation 约 10-12%；
  rotation 约 3-5%。因此 **far/translation/rotation 必须靠 3 round 起步 + 交替配对 + 看每 round
  差值稳定性**来降低误判，而不是把 1.5/1.0 当统计显著性。
- 配对交替（A,B,B,A）能抵消随时间缓慢漂移的系统项（温度/负载/场景抽签的慢变部分），
  但不能抵消单次 attempt 的独立高方差；所以"每 round 差值"和"配对均值"会同时报告。
- 若业务风险偏好更严（例如旋转权重 35 分、或现场只跑一次），可下调阈值（如 mean -1.0、
  best -0.5）并接受更高误判率，或增加 rounds；反之放宽阈值必须写进本次评测的 `protocol` 记录。

### 3.3 分数可比性硬约束

以下任一不同，A/B 分数**不可比**，不得拼接进同一个结论：

1. 仿真器二进制/配置（尤其命中判定：`hit_detection` 与 11-27 修复）；
2. tracking YAML、`configs/simulation.yaml`、`simulation/simulator/config.toml` 场景参数
   （baseline/candidate 之间如必须不同，只能差在被测变量上，且逐项记录）；
3. bench 参数（`--seconds`、`--attempts`、`--attempt-retries`、`--record`、`--lock`）；
4. 机器/显示/GPU 状态（见 §5：训练/其它 GPU 任务同时存在时整批作废）；
5. `--scene`（教学默认场景）与 `--phase`（官方口径）的结果不能互相替代。

本工具会把上述输入的 SHA-256、git HEAD、协议参数、GPU 快照写入 `ab_result.json` /
`provenance.json`，作为"可比性"证据。

## 4. 判定规则（算法）

### 4.1 角色

- baseline：`--baseline NAME`，未给出时取**第一个臂**；
- candidate：其余所有臂（支持 2 个以上臂；每个 candidate 独立对 baseline 判定）；
- 所有臂按 §1.4 交替顺序执行，测完统一判定。

### 4.2 硬条件：attempt 全有效

baseline 与每个 candidate 都必须满足：session 全完成（返回码 0、`run_summary.ok`），
每臂累计 attempt 数 = `rounds × attempts`，且其中**每一个** attempt 都有效（有效性定义见 §1.2）。
本工具**不提供**"跳过无效 attempt"或"只取高不要求有效性"的开关：证据不足即未通过。

### 4.3 PASS 条件（默认阈值）

记 Bbest/Bmean 为 baseline 全部有效 attempt 的 best/mean DPS，Cbest/Cmean 为 candidate 的同口径值：

```text
attempt 全有效  AND
Cmean >= Bmean - max_mean_drop   (默认 1.5 DPS)  AND
Cbest >= Bbest - max_best_drop   (默认 1.0 DPS)  AND
[可选] C命中率 >= B命中率 - max_hit_drop_pt   (默认不启用)
```

- `--max-mean-drop` / `--max-best-drop` / `--max-hit-drop-pt` 可配置；命中率门槛默认不启用，
  因为命中率与 DPS 高度相关且受 QF/抽签影响，建议只在机制类改动（如检测覆盖率）时打开；
- 计算用"全部有效 attempt 汇总"（默认 4-6 次），不是每个 session 单独比；
  同时输出每 round 的配对差值，便于人读复核；
- best 为全部有效 attempt 取高：默认 4 次窗口的 best 比官方 best-of-2 更乐观，但两臂同口径，
  Δbest 仍可作为"上限是否塌"的守门指标；主判据是 Δmean。

### 4.4 判定与退出码

| 条件 | 输出 | 退出码 |
|---|---|---:|
| 所有 candidate 的 §4.3 条件全部满足 | `VERDICT=PASS` | 0 |
| 任一 candidate 不满足（含无效 attempt、无有效数据） | `VERDICT=REGRESS` | 1 |
| 用法/输入/编排错误（缺文件、输出目录非空、GPU guard 失败等） | 打印错误，不产生判定 | 2 |
| 用户 Ctrl-C 中断 | 打印中断，不产生判定 | 130 |

- stdout 最后一行固定是 `VERDICT=...`；`ab_result.json` 的 `verdict` / `exit_code` 同值可机读；
- `REGRESS` 的 `comparisons.<candidate>.reasons` 会列出具体未过项：
  `attempts_valid` / `mean_drop` / `best_drop` / `hit_rate_drop`；
- 判 `REGRESS` 后若怀疑是噪声抽签：不要删改已有证据；用新的输出目录、更多 rounds 重跑整批。

### 4.5 多臂与多候选

- 3 臂示例：baseline + candA（改配置）+ candB（改二进制），顺序 R1=A,B,C；R2=C,B,A；
- 每个 candidate 分别与同一 baseline 比较；所有 candidate 都 PASS 才整体 PASS；
- 同一臂可只在 env 上不同（A/B 配置切换），也可在 binary/tracking/sim_binary 上不同。

## 5. 8 GB 显存 / 单 GPU：训练与评测隔离

### 5.1 冲突来源

- **hybrid 评测**：bench 每个 session 启动 `scripts/pose_gpu_server.py`（PyTorch/Ultralytics，
  加载仓库外 pose 权重，[bench.py](../experiments/bench.py):529-539），会占用 CUDA 上下文与显存；
- **仿真器渲染**：Daedalus（Bevy）以 60 fps 渲染 X11 窗口，bench 还要整窗截图/录屏
  （[config.toml](../simulation/simulator/config.toml):6-7 的 `max_fps`）；即使 opencv 线也依赖 GPU/X11；
- **NN 训练**（仓外，如第三讲 pose 权重训练）：PyTorch 训练在小 batch 下也要数 GB 显存；
- 注意：仓库里的 `build/training` 是**被测运行程序**（bench 自己启动，[bench.py](../experiments/bench.py):549），
  它不是本节的"训练"；本节"训练"指另行发起的神经网络训练/微调任务。

8 GB 单卡上的粗略预算（实际以 `nvidia-smi` 实测为准，并写入证据）：

| 组件 | 估算显存 | 说明 |
|---|---:|---|
| 桌面/X11 + 仿真器渲染 | 1-2 GB | Bevy 窗口 + 录制/截图 |
| hybrid pose worker（YOLO） | 1-2 GB | 每个 hybrid session 启停 |
| NN 训练（小 batch） | 3-5 GB | 仓外训练任务 |
| 三者叠加 | 5-9 GB | 8 GB 卡会 OOM 或触发回读/换页，DPS 不可信 |

### 5.2 硬规则（评测期间）

1. **时间片独占**：一次 `ab_eval.py` 全程（约 10-30 min/项）不得运行 NN 训练、微调、
   数据集预处理、模型导出；反之训练期间也不要跑评测。单卡无法用 `CUDA_VISIBLE_DEVICES`
   把训练与评测分到不同 GPU。
2. **锁**：bench 的 `--lock`（`/tmp/rm_closedloop.lock`）只串行化 bench 会话本身；训练/其它
   GPU 任务应同样放进这把锁，避免与 bench 交错：
   ```bash
   flock /tmp/rm_closedloop.lock <训练命令>
   ```
   同时不要在 ab_eval 运行期间启动官方验收脚本或第二次 A/B：它们虽然会等锁，但会打乱
   A/B 的"同批次交替"配对，使证据不可比。
3. **GPU guard**：hybrid 评测建议始终加
   `--gpu-guard --gpu-min-free-mb 1500`。工具在**每个 session 启动前**检查：
   `nvidia-smi --query-compute-apps=pid,process_name,used_memory` 无其它计算进程，且
   `memory.free >= 阈值`；不满足则拒绝启动（退出码 2，不产生判定）。开始/结束的 GPU 快照
   始终写入 provenance（有 `nvidia-smi` 时）。
4. **训练收尾**：训练进程退出后 CUDA 缓存/上下文释放有延迟；等 `nvidia-smi` 显存回落到
   基线（或确认进程已退出）再开始评测；不要 `kill -9` 后立即开测。
5. **其它干扰源**：浏览器视频/远程桌面/其它 GUI/录屏软件/第二个仿真器窗口；评测期间关闭。
   编译（`cmake --build -j`）虽以 CPU 为主，但会抢 CPU/内存/IO，影响 60 fps 渲染，评测期间禁止。
6. **hybrid 遗留进程**：每个 session bench 会启停 pose worker；异常退出可能残留
   `pose_gpu_server`。ab_eval 在超时/返回码非 0 时会清理仍指向本次 run 目录的遗留进程；
   评测前也应手动确认：
   ```bash
   nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv
   pgrep -af 'pose_gpu_server|daedalus|build/training'
   ```

### 5.3 推荐执行流程

**评测前（GPU 空闲窗口）**
1. 确认无训练/其它 CUDA 任务：`nvidia-smi` 的 compute apps 为空、显存接近基线；
2. 冻结被测输入（baseline/candidate 二进制 + tracking + sim_binary），记录 SHA-256（工具自动做）；
3. `--dry-run` 核对命令（phase 映射、臂路径、env）；
4. 确认 X11 会话可用（`DISPLAY` 已设置）、只开一个仿真器、关闭录屏/会议/视频等。

**评测中**
- 不碰键鼠/不切换窗口（bench 用 X11 focus 注入 F6/F7/F9）；不启动编译/训练；
- 关注 `eval.log` 中每 session 的 rc/summary_ok/attempt/best/mean；出现无效 attempt 或
  rc!=0 时本次证据按 §5.4 处理。

**评测后**
1. 看 `VERDICT=` 与 `AB_REPORT.md` 的 checks 表；`REGRESS` 先看 `reasons` 是
   `attempts_valid`（执行/环境问题）还是 `mean_drop/best_drop`（真实指标）；
2. 保存整个输出目录（不可改），必要时另起新目录复测；
3. 复核 `provenance.json` 的 `gpu.before/after` 与每 session 的 `lock_wait_seconds`，
   确认评测期间无外部 GPU 任务。

### 5.4 证据作废与重跑规则

出现以下任一情况，**整批作废**并在新的输出目录重跑（不拼接、不手工删 session）：

- `nvidia-smi` 在 before/after 快照或 guard 检查中出现其它计算进程、显存低于阈值；
- 评测期间启动了训练/编译/第二个仿真器/官方验收脚本；
- bench 异常退出、超时、遗留进程被清理、无效 attempt；
- 同一臂两 round 的 session 耗时异常（>2× 中位数），或 `lock_wait_seconds` 异常大（说明在等锁，
  期间可能有别的测量任务）；
- 判定落在阈值边缘且 round 间差值摆动过大（见 §3.2）：先加 rounds 重测再下结论。

## 6. 工具用法与产物

### 6.1 CLI 摘要

| 参数 | 说明 |
|---|---|
| `--out DIR` | 证据目录，必须不存在或为空（拒绝覆盖历史证据） |
| `--mode opencv|hybrid` | 检测策略（bench `--detector`），默认 opencv |
| `--phase near|far|translation|rotation` | 官方四项口径（推荐） |
| `--scene static|translation|rotation` | 仅选场景、仿真器默认参数（非官方口径） |
| `--targets-x X` | 覆盖 `training.targets_x`；`--scene` 时用于指定距离 |
| `--sim-set K=V` | 追加场景参数（可重复） |
| `--arms FILE` | 臂 JSON 文件/内联 JSON（{arms:[...]}、裸数组、name->arm 对象） |
| `--arm NAME=...` | 内联臂，可重复；格式 `binary:PATH[,tracking:PATH][,env:K=V]...` |
| `--rounds N` | 默认 2；A,B,B,A... 交替 |
| `--attempts N` | 每 round 每臂窗口数，默认 2（官方 2×20 s） |
| `--attempt-retries N` | 默认 1（与官方一致） |
| `--seconds S` | 默认 20 |
| `--baseline NAME` | 默认第一个臂 |
| `--max-mean-drop / --max-best-drop / --max-hit-drop-pt` | 判定阈值（见 §4.3） |
| `--record / --no-record` | 默认开启（官方同款） |
| `--env K=V` | 所有臂共用的 bench `--env`（臂 env 覆盖同名项） |
| `--gpu-guard --gpu-min-free-mb MB` | 每个 session 前的 GPU 空闲检查（§5.2） |
| `--dry-run` | 只打印命令并写 `dry_run_plan.json`，不启动 bench/仿真器 |
| `--eval-lock / --no-eval-lock` | 评测器互斥锁（默认开） |
| `--run-timeout S` | 单 session 超时，默认自动 |

### 6.2 臂定义

- 必填：`name`、`binary`；可选：`tracking`（默认 `configs/lesson05_tracking.yaml`）、
  `env`（对象）、`sim_binary`（默认 `simulation/simulator/target/release/daedalus`）、
  `weights`/`pose_python`（hybrid 覆盖用）、`note`；
- 相对路径按**仓库根**解析；`binary` 可用 `/tmp/...` 快照二进制；
- `env` 必须用 `--env` 语义注入（bench 会过滤外层 `RM_*`），值不要包含换行；
- 内联 `--arm` 形式的值内不要包含逗号（会与字段分隔冲突）；需要复杂配置时用 JSON 文件；
- 示例见 §0。

### 6.3 输出目录

```text
OUT/
  ab_result.json       机器可读总结果：verdict、阈值、每臂 best/mean/std/命中率/发射、
                       每 round 配对差值、checks、全部原始 attempt（含 raw run_summary 条目）
  AB_REPORT.md         人读报告：输入 SHA-256、执行顺序、结果表、判定表、逐 attempt 明细
  provenance.json      冻结输入 SHA-256、git HEAD/porcelain、协议、GPU 开始/结束快照、session 清单
  eval.log             评测器 stdout
  dry_run_plan.json    仅 --dry-run
  runs/rNN/<arm>/<phase>/   bench 完整证据（run_summary.json/run.json/*_scores.json/面板 PNG/录屏/...）
  logs/rNN_<arm>_<phase>.log  对应 bench 的 stdout/stderr
```

`ab_result.json` 关键字段：`schema=rm-ab-eval/v1`、`mode`、`scene`（phase/sim-set 映射与 noise 参考）、
`protocol`（rounds/attempts/seconds/order/official_rule）、`thresholds`、`inputs.files[].sha256`、
`arms.<name>`（best/mean/std/hit_rate/shots/all_attempts_valid/per_round）、`sessions[]`（含 attempts）、
`comparisons.<candidate>`（delta_best/delta_mean/paired_rounds/checks/passed/reasons）、`verdict`。

### 6.4 dry-run

`--dry-run` 仍会做输入预检（缺 binary 只告警、缺 bench/tracking/sim 报错）、算出完整执行顺序，
逐条打印 `cd <仓库根> && bash experiments/run.sh ...`，并写 `OUT/dry_run_plan.json`；
不启动 bench/仿真器，不打印 VERDICT。**正式评测前必须先 dry-run 核对 phase 映射与臂路径。**

### 6.5 与官方验收脚本的分工

| 任务 | 用哪个 |
|---|---|
| 官方四项加权分/最终验收证据（best-of-2 + P90 投影） | `scripts/run_final_acceptance_20261127.sh` |
| 同一场景 baseline vs candidate 非回归判定（多 round 交替配对） | `experiments/ab_eval.py`（本协议） |
| 训练/仿真器/编译 | 都不做；由主控在空闲 GPU 窗口另行执行 |

## 7. 局限与非目标

- 只测**计分面板 DPS/命中率/发射数/attempt 有效性**；不覆盖延迟（processing/result_age）、
  旋转非 QF 几何命中率、rotation_used 覆盖率、尾延迟等机制指标——这些需用
  `experiments/analyze_run.py` / 逐发 trace 另做（参考 [rotation_coverage_w5.md](rotation_coverage_w5.md)）；
- 非统计显著性检验：阈值是非回归 guard band；far/rotation 单批 4 次窗口的判定仍有 ~10-25% 抽签误判风险，
  需要更强结论时加 rounds（§2/§3.2）；
- 不计算四项加权总分，也不替代官方验收（§1.5/§6.5）；
- hybrid 依赖仓库外权重与 CUDA python 环境（README「hybrid 线的额外依赖」）；
  权重缺失/换权重必须显式记录 SHA-256，否则两臂不可比；
- `display=false` 计分口径不可用：bench 的 `timing.jsonl` 只在 display 分支写
  （[final_acceptance_report_20261127.md](final_acceptance_report_20261127.md) §4.7c），
  评测必须保持默认 display=true；
- 仿真器版本一致是硬前提：11-27 命中判定修复前后数字不可比（§3.3）。

## 8. 现场执行清单（复制使用）

```text
[ ] GPU 空闲：nvidia-smi 无 compute apps、free >= 1500 MiB（8 GB 卡）
[ ] 无训练/编译/官方验收脚本在跑；X11 只开一个仿真器窗口；DISPLAY 已设置
[ ] baseline/candidate 二进制 + tracking + sim_yaml + sim_binary 路径正确，SHA-256 会记录
[ ] --dry-run：phase 映射、sim-set、--env、--lock --record 全部符合预期
[ ] 本次 phase 的 rounds 满足最小样本量（near 2，far/translation/rotation 3）
[ ] ab_eval 运行期间不碰键鼠/不切窗口/不启动其它 GPU 任务
[ ] 结束后看 VERDICT 与 checks；REGRESS 先分执行问题 vs 指标回退
[ ] 保存整个 OUT 目录（含 runs/ 与 logs/），不改写；需重测则新目录整批重跑
[ ] 复核 provenance.json：gpu.before/after、git HEAD、输入哈希、每 session lock_wait_seconds
```

## 9. 关联文档

- 官方验收与四项定义：[final_acceptance_report_20261127.md](final_acceptance_report_20261127.md)、
  [scripts/run_final_acceptance_20261127.sh](../scripts/run_final_acceptance_20261127.sh)
- A/B 判据与历史证据：[fix_ab_results_20261127.md](fix_ab_results_20261127.md)、
  [final_acceptance_report_20261126.md](final_acceptance_report_20261126.md)
- 噪声/环境口径：[environment_matrix.md](environment_matrix.md)、
  [part2a_optimization_report.md](part2a_optimization_report.md)、
  [part2b_optimization_report.md](part2b_optimization_report.md)、
  [dual_line_assessment.md](dual_line_assessment.md)
- 旋转覆盖率 A/B 命令：[rotation_coverage_w5.md](rotation_coverage_w5.md)
- 仿真器命中判定修复（版本不可混表）：[simulator_hit_detection_fix.md](simulator_hit_detection_fix.md)
- bench/运行环境：[bench.py](../experiments/bench.py)、[run.sh](../experiments/run.sh)、
  [ab_eval.py](../experiments/ab_eval.py)
