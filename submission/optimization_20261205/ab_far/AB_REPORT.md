# A/B 非回归评测报告（opencv / 静止 6 m（targets_x=-5.0））

- 生成时间：2026-12-05T11:06:09+08:00
- **判定：VERDICT=PASS**
- 基线臂：`base`；候选臂：`cand`
- 协议：rounds=3，每 round 每臂 attempts=2 x 20 s，attempt-retries=1，--lock 开启，--record 关闭
- 场景：静止 6 m（targets_x=-5.0）；bench scenes=`static`；sim-set：`training.targets_x=-5.0`
- git：HEAD `a03e8308f9de`（heads/final-20261203-full）
- 执行顺序：R1: base -> cand；R2: cand -> base；R3: base -> cand

## 1. 输入冻结（SHA-256）

| 角色 | 路径 | SHA-256 |
|---|---|---|
| tool | /home/minsu/RM/hnurmvision_edu/experiments/ab_eval.py | `0bd427eef172259d…` |
| runner | /home/minsu/RM/hnurmvision_edu/experiments/run.sh | `f25bc337597984a1…` |
| bench | /home/minsu/RM/hnurmvision_edu/experiments/bench.py | `8ebd221edbe49f3f…` |
| sim_yaml | /home/minsu/RM/hnurmvision_edu/configs/simulation.yaml | `5f206289283e6202…` |
| sim_config | /home/minsu/RM/hnurmvision_edu/simulation/simulator/config.toml | `c357784f391defad…` |
| fastdds_profile | /home/minsu/RM/hnurmvision_edu/configs/fastdds_local.xml | `ad076b4f5e707d8d…` |
| arm[base].binary | /tmp/rm_work/training_baseline_a29f8919 | `a29f8919c442f1b0…` |
| arm[base].tracking, arm[cand].tracking | /home/minsu/RM/hnurmvision_edu/configs/lesson05_tracking.yaml | `d836831e5108bdd5…` |
| arm[base].sim_binary, arm[cand].sim_binary | /home/minsu/RM/hnurmvision_edu/simulation/simulator/target/release/daedalus | `5741cf3f0359fc08…` |
| arm[cand].binary | /home/minsu/RM/hnurmvision_edu/build/training | `6948a1012253c698…` |

## 2. 每臂结果（全部有效 attempt 汇总）

| 臂 | 有效/总数 | best DPS | mean DPS | std | 命中率 | 命中/发射 | 会话数 |
|---|---:|---:|---:|---:|---:|---:|---:|
| base | 6/6 | 92.38 | 90.60 | 1.94 | 100.00% | 1094/1094 | 3 |
| cand | 6/6 | 91.39 | 89.65 | 1.46 | 100.00% | 1083/1083 | 3 |

## 3. 配对差值（按 round）

### `base` -> `cand`

| round | baseline best/mean | candidate best/mean | Δbest | Δmean |
|---|---:|---:|---:|---:|
| R1 | 92.38 / 89.68 | 89.41 / 88.91 | -2.97 | -0.78 |
| R2 | 91.46 / 91.43 | 91.39 / 91.39 | -0.08 | -0.04 |
| R3 | 91.47 / 90.68 | 89.41 / 88.66 | -2.06 | -2.01 |

聚合：Δbest = -0.99 DPS，Δmean = -0.94 DPS；配对均值 Δmean = -0.94 ± 1.00 DPS。

| 检查项 | 要求 | 实测 | 结果 |
|---|---|---|---|
| attempt 全有效 | 全部 attempt 有效且 session 完整 | baseline 有效 6/6（session 全完成=True）；candidate 有效 6/6（session 全完成=True） | 通过 |
| best DPS 非回归 | Δbest >= -1 DPS | Δbest=-0.99 DPS，要求 >= -1 | 通过 |
| mean DPS 非回归 | Δmean >= -1.5 DPS | Δmean=-0.94 DPS，要求 >= -1.5 | 通过 |

**该候选结论：通过（非回归）**

## 4. 逐 attempt 原始数据

| round | 臂 | attempt / stem | status | DPS | 命中/发射 | 命中率% | 时长 s | 有效 | 备注 |
|---|---|---|---|---:|---:|---:|---:|---|---|
| R1 | base | 1 / static_1 | ok | 92.38 | 186/186 | 100.00 | 20.13 | 是 |  |
| R1 | base | 2 / static_2 | ok | 86.99 | 175/175 | 100.00 | 20.12 | 是 |  |
| R1 | cand | 1 / static_1 | ok | 89.41 | 180/180 | 100.00 | 20.13 | 是 |  |
| R1 | cand | 2 / static_2 | ok | 88.41 | 178/178 | 100.00 | 20.13 | 是 |  |
| R2 | cand | 1 / static_1 | ok | 91.39 | 184/184 | 100.00 | 20.13 | 是 |  |
| R2 | cand | 2 / static_2 | ok | 91.38 | 184/184 | 100.00 | 20.14 | 是 |  |
| R2 | base | 1 / static_1 | ok | 91.39 | 184/184 | 100.00 | 20.13 | 是 |  |
| R2 | base | 2 / static_2 | ok | 91.46 | 184/184 | 100.00 | 20.12 | 是 |  |
| R3 | base | 1 / static_1 | ok | 89.89 | 181/181 | 100.00 | 20.14 | 是 |  |
| R3 | base | 2 / static_2 | ok | 91.47 | 184/184 | 100.00 | 20.12 | 是 |  |
| R3 | cand | 1 / static_1 | ok | 89.41 | 180/180 | 100.00 | 20.13 | 是 |  |
| R3 | cand | 2 / static_2 | ok | 87.92 | 177/177 | 100.00 | 20.13 | 是 |  |

## 5. 口径与噪声提示

- 本项历史单发波动参考：远静止历史单发极差可达 16.9 DPS；建议 rounds >= 3（本次 3）。
- 判定是固定 guard band 的非劣检验（mean/best 阈值），不是统计显著性检验；best 为全部有效 attempt 取高（默认 4 次），与官方 best-of-2 不同，但两臂同口径故 Δ 仍可比较。
- baseline 与 candidate 必须使用同一仿真器二进制/配置（本报告 §1 已记录 SHA-256）；不同仿真器命中判定版本的分数不可混表，见 docs/simulator_hit_detection_fix.md。
- 完整评测口径、最小样本量、噪声阈值依据与 GPU 隔离要求见 docs/ab_protocol.md。

## 6. 复现与产物

```bash
cd /home/minsu/RM/hnurmvision_edu
experiments/ab_eval.py --out /tmp/rm_work/ab_far_v2 --mode opencv --phase far --rounds 3 --attempts 2 --arm base=binary:/tmp/rm_work/training_baseline_a29f8919,tracking:configs/lesson05_tracking.yaml --arm cand=binary:build/training,tracking:configs/lesson05_tracking.yaml,env:RM_MOTION_VALID_HORIZON_MS=260 --no-record
```

- JSON 结果：/tmp/rm_work/ab_far_v2/ab_result.json
- Markdown 报告：/tmp/rm_work/ab_far_v2/AB_REPORT.md
- 冻结输入/执行记录：/tmp/rm_work/ab_far_v2/provenance.json
- 评测日志：/tmp/rm_work/ab_far_v2/eval.log
- 各 session 证据：/tmp/rm_work/ab_far_v2/runs
- 各 session stdout/stderr：/tmp/rm_work/ab_far_v2/logs
