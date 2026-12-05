# A/B 非回归评测报告（opencv / 平移 4.5 m（targets_x=-6.5，A=0.5 m，T=pi））

- 生成时间：2026-12-05T10:48:52+08:00
- **判定：VERDICT=PASS**
- 基线臂：`base`；候选臂：`cand`
- 协议：rounds=2，每 round 每臂 attempts=2 x 20 s，attempt-retries=1，--lock 开启，--record 关闭
- 场景：平移 4.5 m（targets_x=-6.5，A=0.5 m，T=pi）；bench scenes=`translation`；sim-set：`training.targets_x=-6.5`, `training.translation_amplitude=0.5`, `training.translation_period=3.14159265`
- git：HEAD `a03e8308f9de`（heads/final-20261203-full）
- 执行顺序：R1: base -> cand；R2: cand -> base

> 警告：
> - 本项历史单发波动较大，建议 --rounds >= 3（当前 2）；当前判定是固定 guard band 的非劣检验，不代表统计显著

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
| base | 4/4 | 87.42 | 85.94 | 1.48 | 95.45% | 692/725 | 2 |
| cand | 4/4 | 91.38 | 88.80 | 3.05 | 97.54% | 715/733 | 2 |

## 3. 配对差值（按 round）

### `base` -> `cand`

| round | baseline best/mean | candidate best/mean | Δbest | Δmean |
|---|---:|---:|---:|---:|
| R1 | 87.42 / 85.93 | 91.38 / 88.41 | +3.97 | +2.48 |
| R2 | 86.99 / 85.96 | 91.38 / 89.19 | +4.39 | +3.23 |

聚合：Δbest = +3.97 DPS，Δmean = +2.86 DPS；配对均值 Δmean = +2.86 ± 0.53 DPS。

| 检查项 | 要求 | 实测 | 结果 |
|---|---|---|---|
| attempt 全有效 | 全部 attempt 有效且 session 完整 | baseline 有效 4/4（session 全完成=True）；candidate 有效 4/4（session 全完成=True） | 通过 |
| best DPS 非回归 | Δbest >= -1 DPS | Δbest=+3.97 DPS，要求 >= -1 | 通过 |
| mean DPS 非回归 | Δmean >= -1.5 DPS | Δmean=+2.86 DPS，要求 >= -1.5 | 通过 |

**该候选结论：通过（非回归）**

## 4. 逐 attempt 原始数据

| round | 臂 | attempt / stem | status | DPS | 命中/发射 | 命中率% | 时长 s | 有效 | 备注 |
|---|---|---|---|---:|---:|---:|---:|---|---|
| R1 | base | 1 / translation_1 | ok | 87.42 | 176/181 | 97.24 | 20.13 | 是 |  |
| R1 | base | 2 / translation_2 | ok | 84.44 | 170/183 | 92.90 | 20.13 | 是 |  |
| R1 | cand | 1 / translation_1 | ok | 85.44 | 172/181 | 95.03 | 20.13 | 是 |  |
| R1 | cand | 2 / translation_2 | ok | 91.38 | 184/185 | 99.46 | 20.13 | 是 |  |
| R2 | cand | 1 / translation_1 | ok | 87.00 | 175/183 | 95.63 | 20.12 | 是 |  |
| R2 | cand | 2 / translation_2 | ok | 91.38 | 184/184 | 100.00 | 20.13 | 是 |  |
| R2 | base | 1 / translation_1 | ok | 84.93 | 171/179 | 95.53 | 20.13 | 是 |  |
| R2 | base | 2 / translation_2 | ok | 86.99 | 175/182 | 96.15 | 20.12 | 是 |  |

## 5. 口径与噪声提示

- 本项历史单发波动参考：平移历史单发极差 5.5-9.9 DPS；建议 rounds >= 3（本次 2）。
- 判定是固定 guard band 的非劣检验（mean/best 阈值），不是统计显著性检验；best 为全部有效 attempt 取高（默认 4 次），与官方 best-of-2 不同，但两臂同口径故 Δ 仍可比较。
- baseline 与 candidate 必须使用同一仿真器二进制/配置（本报告 §1 已记录 SHA-256）；不同仿真器命中判定版本的分数不可混表，见 docs/simulator_hit_detection_fix.md。
- 完整评测口径、最小样本量、噪声阈值依据与 GPU 隔离要求见 docs/ab_protocol.md。

## 6. 复现与产物

```bash
cd /home/minsu/RM/hnurmvision_edu
experiments/ab_eval.py --out /tmp/rm_work/ab_trans_v1 --mode opencv --phase translation --rounds 2 --attempts 2 --arm base=binary:/tmp/rm_work/training_baseline_a29f8919,tracking:configs/lesson05_tracking.yaml --arm cand=binary:build/training,tracking:configs/lesson05_tracking.yaml,env:RM_MOTION_VALID_HORIZON_MS=260 --no-record
```

- JSON 结果：/tmp/rm_work/ab_trans_v1/ab_result.json
- Markdown 报告：/tmp/rm_work/ab_trans_v1/AB_REPORT.md
- 冻结输入/执行记录：/tmp/rm_work/ab_trans_v1/provenance.json
- 评测日志：/tmp/rm_work/ab_trans_v1/eval.log
- 各 session 证据：/tmp/rm_work/ab_trans_v1/runs
- 各 session stdout/stderr：/tmp/rm_work/ab_trans_v1/logs
