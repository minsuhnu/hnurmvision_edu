# 闭环运行分析：3m_a

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/baselines/20261124_2001/runs/3m_a
- 命令：experiments/bench.py --out experiments/baselines/20261124_2001/runs/3m_a --scenes static,translation,rotation --seconds 20 --attempts 2 --binary /home/minsu/RM/frozen/baseline_20261124_1934/training --tracking /home/minsu/RM/frozen/baseline_20261124_1934/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/baseline_20261124_1934/configs/simulation.yaml --lock --images
- 靶距：3.0 m（targets_x=-8.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "c2d1d7a0789c", "lesson05_tracking.yaml": "e394e7d0dd58"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 4477.810（armor_impact_minimisation；残差 6.2 cm）
- 发射角约定（launch 记录拟合）：yaw +-0.01°，pitch +31.70°（std 0.29°）；弹速 25.0 m/s

**告警：**
- could not fully reproduce settled flag (agreement 0.920); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.913); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.938); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.947); fire gate breakdown is approximate

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 178 | 178 | 100.00 | 88.41 | 0 | 20.1 | 178 | 8.8 | 88.4 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 19.8/21.2 | 65.3/75.4 | 2.00 | 157/976 |
| static | 2 | ok | 178 | 178 | 100.00 | 88.42 | 0 | 20.1 | 179 | 8.9 | 88.4 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 19.1/28.6 | 61.8/76.8 | 2.00 | 174/981 |
| translation | 1 | ok | 166 | 154 | 92.77 | 76.50 | 0 | 20.1 | 166 | 8.2 | 81.0 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 20.0/21.7 | 65.4/77.7 | 1.46 | 173/965 |
| translation | 2 | ok | 164 | 150 | 91.46 | 74.50 | 0 | 20.1 | 164 | 8.1 | 80.0 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 18.8/20.3 | 60.8/70.3 | 1.46 | 169/1019 |
| rotation | 1 | ok | 78 | 33 | 42.31 | 16.41 | 0 | 20.1 | 78 | 3.9 | 25.9 | 49.9 | 55.7 | 49.9 | 49.9 | 43.5 | 0 | 17.9/20.4 | 54.4/69.1 | 1.09 | 94/1084 |
| rotation | 2 | ok | 77 | 37 | 48.05 | 18.38 | 0 | 20.1 | 78 | 3.9 | 34.3 | 52.3 | 57.9 | 52.3 | 52.3 | 41.4 | 0 | 17.6/18.9 | 51.1/63.5 | 1.11 | 82/1122 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 相位切换 |
|---|---|---|---|---|---|
| static | 1 | TRACKING:976（100%） | PnP + statistical mesh observable fit; mounting assumed:976 | 0 / - s | - |
| static | 2 | TRACKING:981（100%） | PnP + statistical mesh observable fit; mounting assumed:981 | 0 / - s | - |
| translation | 1 | TRACKING:965（100%） | PnP + statistical mesh observable fit; mounting assumed:965 | 0 / - s | - |
| translation | 2 | TRACKING:1019（100%） | PnP + statistical mesh observable fit; mounting assumed:1019 | 0 / - s | - |
| rotation | 1 | TRACKING:541（50%）, TEMP_LOST:472（44%）, DETECTING:63（6%）, LOST:8（1%） | PnP + statistical mesh observable fit; mounting assumed:604, no associated detection:450, position/velocity innovation rejected:25, mesh observable refinement rejected:5 | 47 / 0.17 s | TRACKING->TEMP_LOST:47, TEMP_LOST->DETECTING:26, DETECTING->TRACKING:26, TEMP_LOST->TRACKING:21, DETECTING->LOST:6, LOST->DETECTING:6 |
| rotation | 2 | TRACKING:587（52%）, TEMP_LOST:465（41%）, DETECTING:63（6%）, LOST:7（1%） | PnP + statistical mesh observable fit; mounting assumed:650, no associated detection:449, position/velocity innovation rejected:19, mesh observable refinement rejected:4 | 45 / 0.17 s | TRACKING->TEMP_LOST:45, TEMP_LOST->DETECTING:26, DETECTING->TRACKING:26, TEMP_LOST->TRACKING:20, DETECTING->LOST:7, LOST->DETECTING:7 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 976 | -0.05/19.60/-13.81 | 23.97 | 0.00/0.00 | -0.02/0.02 | -3.24/3.24 |
| static | 2 | 981 | -0.05/19.60/-13.81 | 23.97 | 0.00/0.00 | -0.02/0.02 | -3.24/3.24 |
| translation | 1 | 965 | -0.10/16.43/-14.03 | 21.61 | 2.69/3.51 | -0.03/2.52 | -3.20/3.24 |
| translation | 2 | 1019 | -0.12/16.41/-14.03 | 21.60 | 2.68/3.59 | 0.04/2.47 | -3.20/3.24 |
| rotation | 1 | 604 | 0.74/11.97/-14.52 | 18.83 | 5.40/21.23 | -1.31/2.16 | -3.18/3.24 |
| rotation | 2 | 650 | 0.74/12.02/-14.51 | 18.85 | 5.22/20.71 | -1.28/2.28 | -3.19/3.24 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 178 | 178 | 0 | 0 | 0 | 0 | 0 | 6.2 | 0.0 | 0/0/0 | 0 | 0 | 178 | 88.4 | 100.0 |
| static | 2 | 179 | 179 | 0 | 0 | 0 | 0 | 0 | 6.2 | 0.0 | 0/0/0 | 0 | 0 | 178 | 88.4 | 100.0 |
| translation | 1 | 166 | 154 | 12 | 0 | 0 | 0 | 0 | 6.0 | 2.9 | 12/0/0 | 0 | 9 | 163 | 81.0 | 92.8 |
| translation | 2 | 164 | 150 | 14 | 0 | 0 | 0 | 0 | 6.1 | 3.2 | 12/2/0 | 0 | 11 | 161 | 80.0 | 91.5 |
| rotation | 1 | 78 | 33 | 3 | 1 | 41 | 0 | 0 | 6.0 | 2.8 | 28/16/1 | 18 | 19 | 52 | 25.9 | 65.4 |
| rotation | 2 | 78 | 38 | 7 | 1 | 32 | 0 | 0 | 5.9 | 3.8 | 33/6/1 | 29 | 32 | 69 | 34.3 | 85.7 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1133 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.01/0.0/0.005（inferred from io.jsonl） |
| static | 2 | 1158 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.01/0.0/0.005（inferred from io.jsonl） |
| translation | 1 | 1141 | 100.0 | 100.0 | 100.0 | 77.8 | unsettled:253 | command_yaw_jump:128, unexplained:77, measured_yaw_lag:96 | 0.016/0.0/0.01（inferred from io.jsonl） |
| translation | 2 | 1188 | 100.0 | 100.0 | 100.0 | 73.5 | unsettled:315 | measured_yaw_lag:222, command_yaw_jump:157, unexplained:39 | 0.012/0.0/0.01（inferred from io.jsonl） |
| rotation | 1 | 1179 | 50.9 | 50.9 | 50.9 | 26.6 | unsettled:242, no_previous_command:44 | measured_yaw_lag:227, command_yaw_jump:113, measured_pitch_lag:14, unexplained:6, command_pitch_jump:1 | 0.01/0.0/0.01（inferred from io.jsonl） |
| rotation | 2 | 1205 | 52.0 | 52.0 | 52.0 | 24.4 | no_previous_command:43, unsettled:290 | measured_yaw_lag:251, unexplained:19, command_yaw_jump:131, measured_pitch_lag:16, command_pitch_jump:1 | 0.012/0.0/0.01（inferred from io.jsonl） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| static | 2 | 88.42 / 88.41±0.00 | 88.42 / 88.41 | 100.00 / 100.00±0.00 | 100.0 | 100.0 | 356/356 | 0 |
| translation | 2 | 76.50 / 75.50±1.00 | 80.97 / 80.47 | 92.77 / 92.12±0.65 | 92.1 | 100.0 | 304/330 | 0 |
| rotation | 2 | 18.38 / 17.39±0.98 | 34.27 / 30.06 | 48.05 / 45.18±2.87 | 75.5 | 51.1 | 70/155 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
