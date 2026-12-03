# 闭环 run 对比

输出目录：`experiments/baselines/20261124_2001/rotation_ab_compare`。口径与 analyze_run.py 单 run 一致；QF 单列，可转化上界为推断值。

## 0. run 清单

| 标签 | 目录 | 距离 m | 后端 | 每窗口 s | 构建/tracking sha256 |
|---|---|---|---|---|---|
| 冻结基线 | /tmp/rot_frozen01 | 3.0 | opencv | 20.0 | {"training": "c2d1d7a0789c", "lesson05_tracking.yaml": "e394e7d0dd58"} |
| new01_跟踪+火控 | /tmp/rot_new01 | 3.0 | opencv | 20.0 | {"training": "72e4355d1ad6", "lesson05_tracking.yaml": "ffc9d28f2430"} |
| new02_+伪配对抑制 | /tmp/rot_new02 | 3.0 | opencv | 20.0 | {"training": "010967893587", "lesson05_tracking.yaml": "ffc9d28f2430"} |

## 1. 每 attempt 明细

| run | 场景 | # | 状态 | shots | hits | acc% | DPS | 上界DPS | off | launch/s | control% | TRACK% | reacq | proc p50/p95 ms | age p50/p95 ms |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 冻结基线 | rotation | 1 | ok | 89 | 40 | 44.94 | 19.89 | 30.8 | 0 | 4.4 | 52.8 | 52.8 | 0 | 17.7/19.5 | 52.4/64.9 |
| 冻结基线 | rotation | 2 | ok | 87 | 38 | 43.68 | 18.87 | 38.7 | 0 | 4.4 | 50.2 | 50.2 | 0 | 17.6/19.9 | 51.4/64.9 |
| new01_跟踪+火控 | rotation | 1 | ok | 133 | 50 | 37.59 | 24.86 | 44.2 | 0 | 6.6 | 82.7 | 88.9 | 109 | 19.1/20.3 | 60.7/70.2 |
| new01_跟踪+火控 | rotation | 2 | ok | 136 | 55 | 40.44 | 27.32 | 42.2 | 0 | 6.8 | 83.4 | 89.5 | 104 | 19.2/20.4 | 61.4/71.2 |
| new02_+伪配对抑制 | rotation | 1 | ok | 128 | 42 | 32.81 | 20.86 | 39.7 | 0 | 6.3 | 77.9 | 81.3 | 53 | 19.5/27.5 | 62.8/75.8 |
| new02_+伪配对抑制 | rotation | 2 | ok | 119 | 55 | 46.22 | 27.32 | 43.7 | 0 | 5.9 | 76.9 | 81.8 | 74 | 18.1/19.8 | 58.3/67.2 |

## 2. 弹道与门控

| run | 场景 | # | Armor | Body | Env | QF | Expired | QF可转化 | 总可转化 | 归零上界命中 | 近失<4/擦边4-8/远失>8 | can_fire% | settled 子原因 top2 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 冻结基线 | rotation | 1 | 40 | 10 | 1 | 38 | 0 | 22 | 22 | 62 | 29/14/6 | 32.9 | measured_yaw_lag:180, unexplained:17, measured_pitch_lag:33, command_yaw_jump:3 |
| 冻结基线 | rotation | 2 | 38 | 9 | 0 | 41 | 0 | 37 | 40 | 78 | 38/11/1 | 32.9 | measured_yaw_lag:140, measured_pitch_lag:25, unexplained:21, command_yaw_jump:2 |
| new01_跟踪+火控 | rotation | 1 | 50 | 29 | 3 | 51 | 0 | 33 | 39 | 89 | 36/27/20 | 41.2 | measured_yaw_lag:387, measured_pitch_lag:111, command_yaw_jump:14 |
| new01_跟踪+火控 | rotation | 2 | 55 | 37 | 0 | 45 | 0 | 28 | 30 | 85 | 34/17/31 | 50.0 | measured_yaw_lag:313, measured_pitch_lag:54, command_yaw_jump:9 |
| new02_+伪配对抑制 | rotation | 1 | 42 | 11 | 2 | 72 | 0 | 38 | 39 | 80 | 41/32/12 | 42.3 | measured_yaw_lag:351, measured_pitch_lag:65, command_yaw_jump:3 |
| new02_+伪配对抑制 | rotation | 2 | 55 | 20 | 1 | 43 | 0 | 31 | 33 | 88 | 31/23/10 | 38.2 | measured_yaw_lag:337, measured_pitch_lag:103, command_yaw_jump:7, command_pitch_jump:1 |

## 3. 诊断分布（每 attempt top3）

| run | 场景 | # | diagnostic 分布 |
|---|---|---|---|
| 冻结基线 | rotation | 1 | PnP + statistical mesh observable fit; mounting assumed:638, no associated detection:443, position/velocity innovation rejected:17 |
| 冻结基线 | rotation | 2 | PnP + statistical mesh observable fit; mounting assumed:608, no associated detection:454, position/velocity innovation rejected:24 |
| new01_跟踪+火控 | rotation | 1 | PnP + statistical mesh observable fit; mounting assumed:1012, mesh observable refinement rejected:4 |
| new01_跟踪+火控 | rotation | 2 | PnP + statistical mesh observable fit; mounting assumed:1012, mesh observable refinement rejected:2 |
| new02_+伪配对抑制 | rotation | 1 | PnP + statistical mesh observable fit; mounting assumed:792, no associated detection:122, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:28 |
| new02_+伪配对抑制 | rotation | 2 | PnP + statistical mesh observable fit; mounting assumed:878, no associated detection:113, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:46 |

## 4. 场景汇总对比

| 场景 | run | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean | 含QF命中率 mean | control% mean | reacq | hits/shots |
|---|---|---|---|---|---|---|---|---|---|
| rotation | 冻结基线 | 2 | 19.89 / 19.38±0.51 | 38.74 / 34.78 | 44.94 / 44.31 | 77.9 | 51.5 | 0 | 78/176 |
| rotation | new01_跟踪+火控 | 2 | 27.32 / 26.09±1.23 | 44.24 / 43.23 | 40.44 / 39.02 | 61.7 | 83.1 | 213 | 105/269 |
| rotation | new02_+伪配对抑制 | 2 | 27.32 / 24.09±3.23 | 43.71 / 41.72 | 46.22 / 39.52 | 67.4 | 77.4 | 127 | 97/247 |

---

生成：python3 experiments/analyze_run.py --compare RUN_A RUN_B [--labels A,B]；每个 run 的 summary.json/md 也一并更新。
