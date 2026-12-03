# A/B 非回归评测报告（opencv / 旋转 4.5 m（targets_x=-6.5，omega=2.0））

- 生成时间：2026-12-03T22:55:19+08:00
- **判定：VERDICT=PASS**
- 基线臂：`base`；候选臂：`m8`, `m6`
- 协议：rounds=1，每 round 每臂 attempts=2 x 20 s，attempt-retries=1，--lock 开启，--record 关闭
- 场景：旋转 4.5 m（targets_x=-6.5，omega=2.0）；bench scenes=`rotation`；sim-set：`training.targets_x=-6.5`, `training.rotation_speed=2.0`
- git：HEAD `54560ebb1679`（sprint-20261201）
- 执行顺序：R1: base -> m8 -> m6

> 警告：
> - 本项历史单发波动较大，建议 --rounds >= 3（当前 1）；当前判定是固定 guard band 的非劣检验，不代表统计显著

## 1. 输入冻结（SHA-256）

| 角色 | 路径 | SHA-256 |
|---|---|---|
| tool | /home/minsu/RM/hnurmvision_edu/experiments/ab_eval.py | `0bd427eef172259d…` |
| runner | /home/minsu/RM/hnurmvision_edu/experiments/run.sh | `f25bc337597984a1…` |
| bench | /home/minsu/RM/hnurmvision_edu/experiments/bench.py | `8ebd221edbe49f3f…` |
| sim_yaml | /home/minsu/RM/hnurmvision_edu/configs/simulation.yaml | `5f206289283e6202…` |
| sim_config | /home/minsu/RM/hnurmvision_edu/simulation/simulator/config.toml | `c357784f391defad…` |
| fastdds_profile | /home/minsu/RM/hnurmvision_edu/configs/fastdds_local.xml | `ad076b4f5e707d8d…` |
| arm[base].binary, arm[m8].binary, arm[m6].binary | /home/minsu/RM/hnurmvision_edu/build/training | `a29f8919c442f1b0…` |
| arm[base].tracking | /home/minsu/RM/hnurmvision_edu/configs/lesson05_tracking.yaml | `d836831e5108bdd5…` |
| arm[base].sim_binary, arm[m8].sim_binary, arm[m6].sim_binary | /home/minsu/RM/hnurmvision_edu/simulation/simulator/target/release/daedalus | `5741cf3f0359fc08…` |
| arm[m8].tracking | /tmp/dsh_eval/tracking_mesh8.yaml | `93b63677e164b6bc…` |
| arm[m6].tracking | /tmp/dsh_eval/tracking_mesh6.yaml | `4c1a250cbbffc8a6…` |

## 2. 每臂结果（全部有效 attempt 汇总）

| 臂 | 有效/总数 | best DPS | mean DPS | std | 命中率 | 命中/发射 | 会话数 |
|---|---:|---:|---:|---:|---:|---:|---:|
| base | 2/2 | 87.99 | 87.70 | 0.41 | 99.16% | 353/356 | 1 |
| m8 | 2/2 | 88.41 | 88.16 | 0.35 | 99.16% | 355/358 | 1 |
| m6 | 2/2 | 89.97 | 89.44 | 0.76 | 99.72% | 360/361 | 1 |

## 3. 配对差值（按 round）

### `base` -> `m8`

| round | baseline best/mean | candidate best/mean | Δbest | Δmean |
|---|---:|---:|---:|---:|
| R1 | 87.99 / 87.70 | 88.41 / 88.16 | +0.42 | +0.46 |

聚合：Δbest = +0.42 DPS，Δmean = +0.46 DPS；配对均值 Δmean = +0.46 ± 0.00 DPS。

| 检查项 | 要求 | 实测 | 结果 |
|---|---|---|---|
| attempt 全有效 | 全部 attempt 有效且 session 完整 | baseline 有效 2/2（session 全完成=True）；candidate 有效 2/2（session 全完成=True） | 通过 |
| best DPS 非回归 | Δbest >= -1 DPS | Δbest=+0.42 DPS，要求 >= -1 | 通过 |
| mean DPS 非回归 | Δmean >= -1.5 DPS | Δmean=+0.46 DPS，要求 >= -1.5 | 通过 |

**该候选结论：通过（非回归）**

### `base` -> `m6`

| round | baseline best/mean | candidate best/mean | Δbest | Δmean |
|---|---:|---:|---:|---:|
| R1 | 87.99 / 87.70 | 89.97 / 89.44 | +1.98 | +1.74 |

聚合：Δbest = +1.98 DPS，Δmean = +1.74 DPS；配对均值 Δmean = +1.74 ± 0.00 DPS。

| 检查项 | 要求 | 实测 | 结果 |
|---|---|---|---|
| attempt 全有效 | 全部 attempt 有效且 session 完整 | baseline 有效 2/2（session 全完成=True）；candidate 有效 2/2（session 全完成=True） | 通过 |
| best DPS 非回归 | Δbest >= -1 DPS | Δbest=+1.98 DPS，要求 >= -1 | 通过 |
| mean DPS 非回归 | Δmean >= -1.5 DPS | Δmean=+1.74 DPS，要求 >= -1.5 | 通过 |

**该候选结论：通过（非回归）**

## 4. 逐 attempt 原始数据

| round | 臂 | attempt / stem | status | DPS | 命中/发射 | 命中率% | 时长 s | 有效 | 备注 |
|---|---|---|---|---:|---:|---:|---:|---|---|
| R1 | base | 1 / rotation_1 | ok | 87.41 | 176/179 | 98.32 | 20.13 | 是 |  |
| R1 | base | 2 / rotation_2 | ok | 87.99 | 177/177 | 100.00 | 20.12 | 是 |  |
| R1 | m8 | 1 / rotation_1 | ok | 87.91 | 177/179 | 98.88 | 20.13 | 是 |  |
| R1 | m8 | 2 / rotation_2 | ok | 88.41 | 178/179 | 99.44 | 20.13 | 是 |  |
| R1 | m6 | 1 / rotation_1 | ok | 89.97 | 181/181 | 100.00 | 20.12 | 是 |  |
| R1 | m6 | 2 / rotation_2 | ok | 88.90 | 179/180 | 99.44 | 20.13 | 是 |  |

## 5. 口径与噪声提示

- 本项历史单发波动参考：旋转历史单发极差 6.5 DPS；建议 rounds >= 3（本次 1）。
- 判定是固定 guard band 的非劣检验（mean/best 阈值），不是统计显著性检验；best 为全部有效 attempt 取高（默认 4 次），与官方 best-of-2 不同，但两臂同口径故 Δ 仍可比较。
- baseline 与 candidate 必须使用同一仿真器二进制/配置（本报告 §1 已记录 SHA-256）；不同仿真器命中判定版本的分数不可混表，见 docs/simulator_hit_detection_fix.md。
- 完整评测口径、最小样本量、噪声阈值依据与 GPU 隔离要求见 docs/ab_protocol.md。

## 6. 复现与产物

```bash
cd /home/minsu/RM/hnurmvision_edu
experiments/ab_eval.py --out /tmp/dsh_eval/ab_mesh --mode opencv --phase rotation --rounds 1 --attempts 2 --arms /tmp/dsh_eval/arms_mesh.json --no-record
```

- JSON 结果：/tmp/dsh_eval/ab_mesh/ab_result.json
- Markdown 报告：/tmp/dsh_eval/ab_mesh/AB_REPORT.md
- 冻结输入/执行记录：/tmp/dsh_eval/ab_mesh/provenance.json
- 评测日志：/tmp/dsh_eval/ab_mesh/eval.log
- 各 session 证据：/tmp/dsh_eval/ab_mesh/runs
- 各 session stdout/stderr：/tmp/dsh_eval/ab_mesh/logs
