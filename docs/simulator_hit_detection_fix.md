# 仿真器命中判定漏计修复（2026-11-27）

## 结论

此前多份报告里记为“旋转靶环境上限、不可由程序侧消除”的 swept `QueryFailure` **属实，是仿真器命中判定 bug**：
Parry 的 swept 查询把“已进入装甲、但数值上未收敛”的整发判成失败，旧代码随即丢弃整发伤害。
另外还发现第二类**静默漏检**：线性 swept 查询对“球体浅擦装甲板角点/边缘”返回 `None`，整发直接穿过装甲且不产生任何错误标记。

这两类问题都会让计分面板**漏计真实命中**。按项目负责人要求，本轮直接修复仿真器本身：

| 指标（旋转 4.5 m，同一 `build/training`，2×20 s） | 修复前（HEAD 仿真器） | 修复后 |
|---|---:|---:|
| 弹丸终端分类 | Armor 291 / Body 7 / Env 18 / **QF 104** | Armor 372 / Body 13 / Env 23 / **QF 0** |
| 面板命中率（两次） | 64.74% / 67.53% | **90.97% / 90.91%** |
| 面板 DPS（两次） | 50.17 / 51.66 | **70.03 / 69.53** |
| 固定步耗时 p95（最近 500 步中位 / 最大） | 2.15 / 2.59 ms | 2.56 / 3.34 ms |

真实历史日志回放中，**117/117 发此前被判 `QueryFailure` 的弹丸全部恢复为有效接触**：
103 发按前向装甲规则计为 Armor，14 发是装甲板边缘/侧面擦碰，按既有规则仍是 Body（不再整发丢弃）。
计分语义（前向装甲判定、InitialOverlap、Body/Environment、伤害/epoch/off_target）、配置、靶运动与开火规则都没有改动。

> 修复前产生的历史分数包含 QF 损失，与修复后分数**不可直接混表**；如需正式对比，应在同一新二进制上重跑矩阵。

## 1 诊断

### 1.1 现场数据

`/home/minsu/RM/r62_rot/hits.jsonl`（旋转靶 4.5 m、`rotation_speed=2.0`、swept 模式）共 396 发：

| 终端分类 | 数量 | 占比 |
|---|---:|---:|
| Armor | 234 | 59.1% |
| QueryFailure | **117** | **29.5%（占 Armor+QF 的 33.3%）** |
| Body | 25 | 6.3% |
| Environment | 20 | 5.1% |

117 发 QF 全部来自旋转靶（`selected=2`）。`hits.jsonl` 中该次会话累计 `failures=117, impacts=396`。

### 1.2 根因 A：Failed/OutOfIterations 被扩大成整发失败

旧 `ballistics.rs::first_hit()` 对每个运动物体调用 `cast_interval()`；Parry 对旋转三角网格返回
`ShapeCastStatus::Failed / OutOfIterations` 时，代码递归细分 4 层，若仍失败则在最深层返回 `Err(())`。
`first_hit` 把这个 `Err` 原样上抛，`advance()` 随即把**整发**标记为 `ImpactKind::QueryFailure`：

```text
terminal = Some((ImpactKind::QueryFailure, None, t));
```

最小复现实例（r62_rot shot 35，失败段起点）：

```text
t = 4.843749806 s, dt = 1/960 s
position = (-6.725245, -0.045086, 0.032227) m
velocity = (24.999157, -1.605222, 0.199177) m/s
```

该位置恰好是靶心（x=-6.5 m）前方约 0.225 m 的**前装甲表面**；旧版 cast 在 4 层细分中每个区间都返回
`status=Failed, toi≈0.000943`，最终判 QF。用解析几何回放（`experiments/round13/gt_armor.py`）核对：
117 发 QF 中有 100 发与装甲板面几何接触时间重合（QF 时间 − 几何首次接触时间中位数 −1 ms；
不存在“几何接触早于 QF 超过 2 ms”的弹丸）。**即 QF 是命中被丢弃，而不是脱靶。**

### 1.3 根因 B：线性查询的浅接触静默漏检

对静态/平移物体（角速度为零）旧代码走 `query::cast_shapes`。实测 Parry 在 `target_distance=0` 时对
“球心离装甲板角点约 3 mm、已经侵入球半径”的掠射返回 `Ok(None)`；同一查询把 `target_distance` 改为 0.1 mm
才报告命中。更糟的是，若某段漏检，下一段可能把“球已嵌入板内”的接触判成 `InitialOverlap`（不计伤害），
造成连续漏计。仓库中既有的解析矩阵测试（`analytic_false_positive_negative_matrix_*`）在 HEAD 上就是红的：

| 基线（HEAD） | 假阴性 | 假阳性 | QueryFailure |
|---|---:|---:|---:|
| 单段扫掠（38856 例） | 34 | 0 | 0 |
| 生产分段（38856 例） | 137 | 0 | 0 |

本轮修复后两组均为 **0 / 0 / 0**。

## 2 修复

文件：`simulation/simulator/src/ballistics.rs`（测试：`simulation/simulator/src/ballistics_tests.rs`）。

### 2.1 新增保守推进（conservative advancement）

新增 `nearest_contact()` 与 `advance_to_contact()`：

1. 在给定时刻查询球与物体最近接触；先用 `contact(prediction=0.1 mm)`，无接触则用 `distance()` 得到间隙，
   再按“间隙 / 相对表面速度上界”的 90% 向前推进；
2. 相对表面速度上界 = `|v_ball - v_obj| + |ω_obj| × (bound + |local_center|)`，
   因此单步推进**不可能跨过首次接触**（不会隧穿，也不会凭空造出接触）；
3. 只有真正测到 `dist <= 0.1 mm` 的接触才算命中；`Ok(None)` 是“本段内不可能接触”的证明；
4. 128 步迭代上限只用来越过数值上极难判定的近切路径；超限计为 miss（并写 `scan_exhausted` 计数器），
   绝不因为单个物体查询失败而丢弃整发。所有真实回放/现场会话中该计数器均为 0。

### 2.2 三条判定路径

| 物体类型 | 判定方式 | 原因 |
|---|---|---|
| 计分相关且静止/平移（靶车装甲、底盘、云台、底座） | **只用保守推进**（从段首 t=0 起） | 线性 cast 会漏浅擦角点，且可能报“晚于首次接触”的时间导致前向面被判成 Body |
| 旋转靶（有角速度，计分相关） | cast 只做**负向快筛**；任何 `Some` 或 `Err` 都从 t=0 用保守推进复核；只有 `Ok(None)` 被信任 | 保留旧性能，同时消除 Failed→QF 与“晚接触→Body” |
| 非计分环境遮挡物（地面/围栏/道具） | 保留原 cast 快路径，`Ok(None)` 信任 | 环境不参与计分，且训练场景在观察位与靶之间没有可被穿透的遮挡；避免每段对整张大网格做距离查询（实测可把 p95 从 6.4 ms 拉回 2.6 ms） |

### 2.3 语义保持不变

- 前向装甲判定（`normal2 · front >= 0.01`）、`InitialOverlap`、Body/Environment/off_target、伤害与 epoch 规则原样保留；
- `hit_detection = swept/shadow/legacy`、靶运动、`damage_per_hit`、配置项均未改；
- 仍保留 `ImpactKind::QueryFailure` 作为最后兜底（仅当 Parry 对某形状对完全无法回答 contact/distance 查询时）。

## 3 验证

### 3.1 单元测试

```text
142 passed; 0 failed; 1 ignored   # 1 ignored = 需要外部 hits.jsonl 的回放取证测试
```

新增回归：

- `rotating_armor_impact_is_not_lost_to_query_failure`：r62_rot shot 35 的精确失败段，修复前返回 `Err`（QF），
  修复后返回 `Armor` 命中；
- `shallow_corner_clip_is_not_a_silent_miss`：修复前返回 `None` 的角点浅擦，修复后返回 `Armor`；
  同时验证明显脱靶仍为 `None`。

### 3.2 解析 oracle 矩阵

`analytic_false_positive_negative_matrix_long_sweep` / `..._production_segments`
（球 vs 矩形板，速度 10/25/50/100 m/s、倾角 0/35/70°、静止/平移）：

| 修复后 | 假阴性 | 假阳性 | QueryFailure |
|---|---:|---:|---:|
| 单段扫掠 38856 例 | **0** | **0** | **0** |
| 生产分段 38856 例 | **0** | **0** | **0** |

### 3.3 真实日志回放（`replay_logged_session_against_production_meshes`，`#[ignore]`）

用修复后的判定逐段重放历史 `hits.jsonl`（只重建靶车几何，未使用旧结果）：

| 会话 | 发射 | 结果 |
|---|---:|---|
| r62_rot（旋转 4.5 m） | 396 | **117/117 QF 恢复**：103 Armor + 14 边缘擦碰 Body；`replay_qf=0`、`scan_exhausted=0` |
| r62_rot 原有 Armor 弹 | 234 | 232 发同目标同类别；2 发是飞行中按 F6 切靶（回放固定用发射时 selected，生产用命中时 selected），非判定差异 |
| r62_static | 469 | 469/469 同目标；与记录命中时刻最大误差 2.5 µs |
| r15_trans（平移） | 454 | 298/299 Armor 同目标（1 发切靶）；129/129 Body 保持 Body；`replay_qf=0` |

### 3.4 现场闭环 A/B（同一 `build/training`、同一跟踪配置、旋转场景 2×20 s）

A/B 用 `git show HEAD:simulation/simulator/src/ballistics.rs` 重建 HEAD 仿真器二进制，与修复二进制
在同一命令、同一配置下各跑一次，以隔离仿真器改动：

| 项 | HEAD 仿真器 | 修复后仿真器 |
|---|---:|---:|
| 弹丸分类（合计） | Armor 291 / Body 7 / Env 18 / QF **104** | Armor 372 / Body 13 / Env 23 / QF **0** |
| 命中率 attempt 1 / 2 | 64.74% / 67.53% | **90.97% / 90.91%** |
| DPS attempt 1 / 2 | 50.17 / 51.66 | **70.03 / 69.53** |
| 固定步耗时 p95（最近 500 步中位 / 最大） | 2.15 / 2.59 ms | 2.56 / 3.34 ms |

证据目录：`/tmp/hitfix_20261127_old2`（HEAD）、`/tmp/hitfix_20261127_new3`（修复后），均含
`hits.jsonl`、`run_summary.json`、面板截图与配置副本。

### 3.5 性能

- 回放基准（r62_rot，351 发靶车相关弹）：HEAD 0.70 s → 修复后 0.78 s（+11%）；
  静态会话 0.19 s；修复后每会话仅增加约 800 次保守推进 / 3800 步（相对 77 万次候选查询可忽略）。
- 现场固定步 p95：2.15 → 2.56 ms（8.33 ms 物理步预算内），最大 3.34 ms。
- 修复过程中曾出现“所有运动物体都从 0 复核”的版本，p95 涨到 6.4 ms；最终按 2.2 的三条路径收敛，
  非计分环境遮挡物保留 cast 快筛后恢复。

## 4 复现命令

```bash
cd /home/minsu/RM/hnurmvision_edu
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash

# 1) 单元测试（含解析 oracle 矩阵）
cd simulation/simulator
cargo +1.95.0 test --release --locked --offline --no-default-features --features ros2 --bin daedalus

# 2) 历史日志回放（QF 恢复取证）
HIT_REPLAY_LOG=/home/minsu/RM/r62_rot/hits.jsonl HIT_REPLAY_TARGETS_X=-6.5 \
  cargo +1.95.0 test --release --locked --offline --no-default-features --features ros2 \
  --bin daedalus ballistics::tests::replay_logged_session_against_production_meshes \
  -- --ignored --exact --nocapture

# 3) 现场 A/B（各跑一次旋转 2×20 s）
python3 experiments/bench.py --out /tmp/hitfix_old --detector opencv --scenes rotation \
  --seconds 20 --attempts 2 --attempt-retries 1 --lock --binary build/training \
  --tracking configs/lesson05_tracking.yaml --sim-yaml configs/simulation.yaml \
  --sim-set training.targets_x=-6.5 --sim-set training.rotation_speed=2.0 \
  --sim <HEAD 或修复后的 simulation/simulator/target/release/daedalus 副本>

# 4) 重新构建交付仿真器
bash scripts/build_simulator.sh
```

## 5 对历史结论的影响

- `docs/round13_optimization_report.md` §1.5、`docs/part2a_optimization_report.md`、
  `docs/environment_matrix.md` §6.2、`docs/final_acceptance_report_20261126.md` /
  `20261127.md` 中“QF 是环境上限、不可由程序侧消除”的结论，按本轮实测更正为**仿真器判定 bug，已修复**；
- 修复前所有含 QF 的旋转分数（面板命中率上限约 63–71% 的说法）只对旧仿真器成立，
  不能与修复后的分数混表；如需正式成绩，应在修复后二进制上重跑四项矩阵；
- 本轮没有修改学员算法代码、配置或计分语义；此前“学员不得改仿真器判定来提分”的考核约束不变，
  本次修复是项目负责人明确要求的环境修复，并已用解析 oracle + 历史日志 + 现场 A/B 三重验证。

## 6 交付物

- 代码：`simulation/simulator/src/ballistics.rs`、`simulation/simulator/src/ballistics_tests.rs`；
- 文档：本报告，以及 README / `docs/environment_matrix.md` §6.2 / `docs/final_acceptance_report_20261127.md`
  的更正注记；
- 运行时二进制：`bash scripts/build_simulator.sh` 已把修复版本安装到
  `simulation/simulator/bin/daedalus`（SHA-256 `5741cf3f0359fc0855bda3003e1824862abb75db7752d07570a5ebbed33251fa`），
  与 §3.4 现场 A/B 所用二进制完全一致。

## 7 剩余限制

1. 旋转靶的非线性 cast 仍作为负向快筛（`Ok(None)` 被信任），以控制每 tick 成本；
   目前没有观测到该路径的静默漏检（GT 回放与 117 发恢复均支持这一点），但若后续出现，
   可把旋转靶也切到“全量保守推进”并接受约 2.5 倍查询开销。
2. 非计分环境遮挡物保留 cast 快路径；训练场景无遮挡，故不影响命中/计分。若将来训练场景加入
   可穿透前必须停弹的掩体，应把掩体也纳入精确扫描。
3. 单个形状对的 contact/distance 查询若被 Parry 完全拒绝（例如某些 Voxel 形状），仍会走
   `QueryFailure` 兜底；本训练场景未触发。
4. `scan_exhausted`（128 步近切上限）按 miss 处理而不是整发 QF；所有回放与现场会话均为 0，
   保留计数器便于后续观测。
