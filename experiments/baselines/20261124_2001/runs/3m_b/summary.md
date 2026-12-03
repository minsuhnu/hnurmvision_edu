# 闭环运行分析：3m_b

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/baselines/20261124_2001/runs/3m_b
- 命令：experiments/bench.py --out experiments/baselines/20261124_2001/runs/3m_b --scenes static,translation,rotation --seconds 20 --attempts 2 --binary /home/minsu/RM/frozen/baseline_20261124_1934/training --tracking /home/minsu/RM/frozen/baseline_20261124_1934/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/baseline_20261124_1934/configs/simulation.yaml --lock --images
- 靶距：3.0 m（targets_x=-8.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "c2d1d7a0789c", "lesson05_tracking.yaml": "e394e7d0dd58"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 4810.118（armor_impact_minimisation；残差 6.3 cm）
- 发射角约定（launch 记录拟合）：yaw +-0.01°，pitch +31.70°（std 0.28°）；弹速 25.0 m/s

**告警：**
- could not fully reproduce settled flag (agreement 0.924); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.928); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.952); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.942); fire gate breakdown is approximate

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 180 | 180 | 100.00 | 89.41 | 0 | 20.1 | 180 | 8.9 | 89.4 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 19.8/23.4 | 63.6/74.3 | 1.00 | 191/957 |
| static | 2 | ok | 179 | 179 | 100.00 | 88.99 | 0 | 20.1 | 179 | 8.9 | 89.0 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 19.9/33.0 | 64.1/81.2 | 1.00 | 224/902 |
| translation | 1 | ok | 169 | 157 | 92.90 | 77.97 | 0 | 20.1 | 170 | 8.4 | 81.0 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 19.0/20.4 | 61.3/71.1 | 1.43 | 160/1016 |
| translation | 2 | ok | 164 | 153 | 93.29 | 76.05 | 0 | 20.1 | 165 | 8.2 | 79.0 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 19.7/21.3 | 63.9/76.6 | 1.45 | 177/980 |
| rotation | 1 | ok | 83 | 36 | 43.37 | 17.88 | 0 | 20.1 | 83 | 4.1 | 32.8 | 51.3 | 56.7 | 51.3 | 51.3 | 43.0 | 0 | 18.7/20.7 | 56.1/71.9 | 1.13 | 102/1057 |
| rotation | 2 | ok | 84 | 38 | 45.24 | 18.87 | 0 | 20.1 | 85 | 4.2 | 29.8 | 52.7 | 57.9 | 52.7 | 52.7 | 41.6 | 0 | 17.8/19.7 | 52.5/65.7 | 1.10 | 108/1083 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 相位切换 |
|---|---|---|---|---|---|
| static | 1 | TRACKING:957（100%） | PnP + statistical mesh observable fit; mounting assumed:957 | 0 / - s | - |
| static | 2 | TRACKING:902（100%） | PnP + statistical mesh observable fit; mounting assumed:902 | 0 / - s | - |
| translation | 1 | TRACKING:1016（100%） | PnP + statistical mesh observable fit; mounting assumed:1016 | 0 / - s | - |
| translation | 2 | TRACKING:980（100%） | PnP + statistical mesh observable fit; mounting assumed:980 | 0 / - s | - |
| rotation | 1 | TRACKING:542（51%）, TEMP_LOST:454（43%）, DETECTING:57（5%）, LOST:4（0%） | PnP + statistical mesh observable fit; mounting assumed:599, no associated detection:434, position/velocity innovation rejected:22, mesh observable refinement rejected:2 | 40 / 0.19 s | TRACKING->TEMP_LOST:40, TEMP_LOST->DETECTING:26, DETECTING->TRACKING:26, TEMP_LOST->TRACKING:15, DETECTING->LOST:3, LOST->DETECTING:3 |
| rotation | 2 | TRACKING:571（53%）, TEMP_LOST:450（42%）, DETECTING:56（5%）, LOST:6（1%） | PnP + statistical mesh observable fit; mounting assumed:627, no associated detection:427, position/velocity innovation rejected:27, mesh observable refinement rejected:2 | 52 / 0.15 s | TRACKING->TEMP_LOST:52, TEMP_LOST->TRACKING:29, TEMP_LOST->DETECTING:24, DETECTING->TRACKING:24, DETECTING->LOST:6, LOST->DETECTING:6 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 957 | -0.05/18.01/-13.97 | 22.79 | 0.00/0.00 | -0.02/0.02 | -3.25/3.25 |
| static | 2 | 902 | -0.09/19.48/-13.81 | 23.89 | 0.00/1.48 | -0.03/0.03 | -3.24/3.25 |
| translation | 1 | 1016 | -0.13/16.54/-14.03 | 21.69 | 2.68/3.54 | -0.05/2.49 | -3.20/3.24 |
| translation | 2 | 980 | 0.01/16.45/-14.03 | 21.62 | 2.67/3.57 | -0.06/2.57 | -3.20/3.24 |
| rotation | 1 | 599 | 0.73/12.17/-14.50 | 18.95 | 5.11/20.59 | -1.31/2.06 | -3.18/3.24 |
| rotation | 2 | 627 | 0.71/11.65/-14.50 | 18.62 | 5.46/20.49 | -1.29/2.37 | -3.18/3.24 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 180 | 180 | 0 | 0 | 0 | 0 | 0 | 6.1 | 0.0 | 0/0/0 | 0 | 0 | 180 | 89.4 | 100.0 |
| static | 2 | 179 | 179 | 0 | 0 | 0 | 0 | 0 | 6.2 | 0.1 | 0/0/0 | 0 | 0 | 179 | 89.0 | 100.0 |
| translation | 1 | 170 | 158 | 12 | 0 | 0 | 0 | 0 | 6.1 | 2.8 | 12/0/0 | 0 | 6 | 163 | 81.0 | 92.9 |
| translation | 2 | 165 | 154 | 11 | 0 | 0 | 0 | 0 | 6.1 | 3.2 | 8/3/0 | 0 | 6 | 159 | 79.0 | 93.3 |
| rotation | 1 | 83 | 36 | 7 | 0 | 40 | 0 | 0 | 6.1 | 3.8 | 35/12/0 | 27 | 30 | 66 | 32.8 | 75.9 |
| rotation | 2 | 85 | 39 | 8 | 0 | 38 | 0 | 0 | 5.9 | 3.0 | 34/8/4 | 22 | 22 | 60 | 29.8 | 71.4 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1148 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.01/0.0/0.005（inferred from io.jsonl） |
| static | 2 | 1126 | 99.9 | 99.9 | 99.9 | 99.8 | no_previous_command:1 | - | 0.01/0.0/0.005（inferred from io.jsonl） |
| translation | 1 | 1178 | 100.0 | 100.0 | 100.0 | 76.1 | unsettled:281 | command_yaw_jump:142, unexplained:36, measured_yaw_lag:193 | 0.012/0.0/0.01（inferred from io.jsonl） |
| translation | 2 | 1158 | 100.0 | 100.0 | 100.0 | 76.0 | unsettled:278 | command_yaw_jump:141, unexplained:76, measured_yaw_lag:112 | 0.016/0.0/0.01（inferred from io.jsonl） |
| rotation | 1 | 1160 | 52.3 | 52.3 | 52.3 | 28.6 | no_previous_command:40, unsettled:235 | measured_yaw_lag:215, command_yaw_jump:107, measured_pitch_lag:13, unexplained:6 | 0.01/0.0/0.01（inferred from io.jsonl） |
| rotation | 2 | 1190 | 52.4 | 52.4 | 52.4 | 27.3 | no_previous_command:47, unsettled:251 | measured_yaw_lag:213, command_yaw_jump:116, measured_pitch_lag:14, unexplained:15 | 0.012/0.0/0.01（inferred from io.jsonl） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| static | 2 | 89.41 / 89.20±0.21 | 89.41 / 89.20 | 100.00 / 100.00±0.00 | 100.0 | 100.0 | 359/359 | 0 |
| translation | 2 | 77.97 / 77.01±0.96 | 80.95 / 79.99 | 93.29 / 93.10±0.20 | 93.1 | 100.0 | 310/333 | 0 |
| rotation | 2 | 18.87 / 18.38±0.50 | 32.78 / 31.29 | 45.24 / 44.31±0.93 | 73.7 | 52.0 | 74/167 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
