# 闭环运行分析：3m_a

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a
- 命令：experiments/bench.py --out experiments/final_20261124_2045/runs/3m_a --scenes static,translation,rotation --seconds 20 --attempts 2 --binary /home/minsu/RM/frozen/final_20261124_2045/training --tracking /home/minsu/RM/frozen/final_20261124_2045/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/final_20261124_2045/configs/simulation.yaml --lock
- 靶距：3.0 m（targets_x=-8.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 6705.922（armor_impact_minimisation；残差 5.0 cm）
- 发射角约定（launch 记录拟合）：yaw +0.01°，pitch +27.44°（std 0.20°）；弹速 25.0 m/s

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 181 | 181 | 100.00 | 89.90 | 0 | 20.1 | 182 | 9.0 | 89.9 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 18.7/19.8 | 60.2/67.7 | 1.00 | 168/1029 |
| static | 2 | ok | 179 | 179 | 100.00 | 88.91 | 0 | 20.1 | 178 | 8.8 | 88.9 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 18.7/20.2 | 59.8/68.0 | 1.00 | 169/1023 |
| translation | 1 | ok | 165 | 157 | 95.15 | 77.98 | 0 | 20.1 | 165 | 8.2 | 78.5 | 97.7 | 98.5 | 97.7 | 97.9 | 1.4 | 6 | 18.7/20.6 | 60.1/68.3 | 1.37 | 169/1023 |
| translation | 2 | ok | 167 | 161 | 96.41 | 79.97 | 0 | 20.1 | 167 | 8.3 | 80.5 | 97.9 | 97.9 | 97.9 | 97.9 | 2.1 | 0 | 18.3/19.2 | 59.1/65.4 | 1.39 | 145/1052 |
| rotation | 1 | ok | 112 | 38 | 33.93 | 18.89 | 0 | 20.1 | 113 | 5.6 | 30.3 | 79.9 | 98.7 | 79.9 | 87.1 | 1.1 | 124 | 18.0/19.0 | 58.3/64.6 | 1.05 | 120/1079 |
| rotation | 2 | ok | 115 | 34 | 29.57 | 16.90 | 0 | 20.1 | 115 | 5.7 | 28.8 | 79.5 | 98.0 | 79.5 | 86.4 | 1.8 | 123 | 17.9/19.1 | 59.4/66.2 | 1.05 | 134/1062 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 目标位置唯一/帧 | 指令唯一/帧 | 相位切换 |
|---|---|---|---|---|---|---|---|
| static | 1 | TRACKING:1029（100%） | PnP + statistical mesh observable fit; mounting assumed:1029 | 0 / - s | 150/1029 | 200/1029 | - |
| static | 2 | TRACKING:1023（100%） | PnP + statistical mesh observable fit; mounting assumed:1023 | 0 / - s | 1/1023 | 1/1023 | - |
| translation | 1 | TRACKING:1002（98%）, TEMP_LOST:14（1%）, DETECTING:6（1%）, LOST:1（0%） | PnP + statistical mesh observable fit; mounting assumed:1003, mesh observable refinement rejected:14, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:5, no candidate meets caller-provided reprojection limit:1 | 11 / 0.02 s | 999/1022 | 987/999 | TRACKING->TEMP_LOST:11, TEMP_LOST->TRACKING:11, DETECTING->TRACKING:3, TRACKING->DETECTING:2, TRACKING->LOST:1, LOST->DETECTING:1 |
| translation | 2 | TRACKING:1030（98%）, TEMP_LOST:22（2%） | PnP + statistical mesh observable fit; mounting assumed:1030, mesh observable refinement rejected:22 | 18 / 0.02 s | 1020/1052 | 1008/1030 | TRACKING->TEMP_LOST:18, TEMP_LOST->TRACKING:18 |
| rotation | 1 | TRACKING:940（87%）, DETECTING:125（12%）, TEMP_LOST:12（1%）, LOST:2（0%） | PnP + statistical mesh observable fit; mounting assumed:942, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:85, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:38, mesh observable refinement rejected:11, no associated detection:3 | 10 / 0.02 s | 1063/1077 | 831/862 | DETECTING->TRACKING:90, TRACKING->DETECTING:87, TRACKING->TEMP_LOST:10, TEMP_LOST->TRACKING:9, LOST->DETECTING:2, TEMP_LOST->DETECTING:1, TRACKING->LOST:1, DETECTING->LOST:1 |
| rotation | 2 | TRACKING:918（86%）, DETECTING:123（12%）, TEMP_LOST:19（2%）, LOST:2（0%） | PnP + statistical mesh observable fit; mounting assumed:920, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:90, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:31, mesh observable refinement rejected:18, no associated detection:3 | 18 / 0.02 s | 1040/1060 | 812/844 | DETECTING->TRACKING:90, TRACKING->DETECTING:87, TRACKING->TEMP_LOST:18, TEMP_LOST->TRACKING:16, LOST->DETECTING:2, TEMP_LOST->DETECTING:2, DETECTING->LOST:1, TRACKING->LOST:1 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 1029 | -0.03/16.12/-4.42 | 16.71 | 0.00/0.99 | 0.01/0.09 | -1.12/1.12 |
| static | 2 | 1023 | -0.03/16.12/-4.42 | 16.71 | 0.00/0.00 | 0.01/0.01 | -1.12/1.12 |
| translation | 1 | 1008 | -0.08/15.36/-4.46 | 16.00 | 2.55/3.62 | 0.07/2.67 | -1.12/1.14 |
| translation | 2 | 1030 | -0.01/15.29/-4.47 | 15.93 | 2.55/3.55 | 0.01/2.65 | -1.12/1.14 |
| rotation | 1 | 1065 | 0.29/3.90/-5.46 | 6.72 | 10.93/15.35 | -1.42/3.54 | -1.15/1.20 |
| rotation | 2 | 1041 | 0.40/3.20/-5.51 | 6.39 | 11.16/15.23 | -1.38/3.70 | -1.15/1.22 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 182 | 182 | 0 | 0 | 0 | 0 | 0 | 4.4 | 0.6 | 0/0/0 | 0 | 0 | 181 | 89.9 | 100.0 |
| static | 2 | 178 | 178 | 0 | 0 | 0 | 0 | 0 | 4.4 | 0.0 | 0/0/0 | 0 | 0 | 179 | 88.9 | 100.0 |
| translation | 1 | 165 | 157 | 8 | 0 | 0 | 0 | 0 | 4.3 | 4.0 | 1/4/3 | 0 | 1 | 158 | 78.5 | 95.2 |
| translation | 2 | 167 | 161 | 6 | 0 | 0 | 0 | 0 | 4.3 | 4.4 | 0/6/0 | 0 | 1 | 162 | 80.5 | 96.4 |
| rotation | 1 | 113 | 38 | 15 | 4 | 56 | 0 | 0 | 3.9 | 4.1 | 22/23/30 | 23 | 23 | 61 | 30.3 | 54.5 |
| rotation | 2 | 115 | 34 | 19 | 8 | 54 | 0 | 0 | 4.0 | 3.9 | 26/29/26 | 24 | 26 | 58 | 28.8 | 50.4 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1198 | 100.0 | 100.0 | 100.0 | 99.1 | unsettled:11 | measured_pitch_lag:11 | 0.016/0.007/0.05（simulation.yaml） |
| static | 2 | 1192 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.016/0.007/0.05（simulation.yaml） |
| translation | 1 | 1193 | 97.6 | 97.6 | 97.6 | 74.6 | unsettled:261, no_previous_command:13 | measured_yaw_lag:253, command_yaw_jump:1, measured_pitch_lag:13 | 0.016/0.007/0.05（simulation.yaml） |
| translation | 2 | 1197 | 97.7 | 97.7 | 97.7 | 76.6 | unsettled:235, no_previous_command:17 | measured_yaw_lag:228, measured_pitch_lag:16 | 0.016/0.007/0.05（simulation.yaml） |
| rotation | 1 | 1200 | 80.1 | 80.1 | 80.1 | 32.0 | no_previous_command:90, unsettled:487 | measured_yaw_lag:479, command_yaw_jump:42, measured_pitch_lag:22 | 0.016/0.007/0.05（simulation.yaml） |
| rotation | 2 | 1196 | 80.0 | 80.0 | 80.0 | 33.7 | unsettled:463, no_previous_command:91 | command_yaw_jump:36, measured_yaw_lag:445, measured_pitch_lag:86 | 0.016/0.007/0.05（simulation.yaml） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| static | 2 | 89.90 / 89.40±0.49 | 89.90 / 89.40 | 100.00 / 100.00±0.00 | 100.0 | 100.0 | 360/360 | 0 |
| translation | 2 | 79.97 / 78.97±0.99 | 80.47 / 79.47 | 96.41 / 95.78±0.63 | 95.8 | 97.8 | 318/332 | 0 |
| rotation | 2 | 18.89 / 17.89±0.99 | 30.32 / 29.57 | 33.93 / 31.75±2.18 | 52.4 | 79.7 | 72/227 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
