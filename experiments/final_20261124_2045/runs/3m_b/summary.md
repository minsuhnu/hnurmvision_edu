# 闭环运行分析：3m_b

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b
- 命令：experiments/bench.py --out experiments/final_20261124_2045/runs/3m_b --scenes static,translation,rotation --seconds 20 --attempts 2 --binary /home/minsu/RM/frozen/final_20261124_2045/training --tracking /home/minsu/RM/frozen/final_20261124_2045/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/final_20261124_2045/configs/simulation.yaml --lock
- 靶距：3.0 m（targets_x=-8.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 7043.948（armor_impact_minimisation；残差 5.0 cm）
- 发射角约定（launch 记录拟合）：yaw +-0.02°，pitch +27.45°（std 0.70°）；弹速 25.0 m/s

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 181 | 181 | 100.00 | 89.89 | 0 | 20.1 | 181 | 9.0 | 89.9 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 20.4/30.6 | 65.7/79.3 | 1.00 | 264/894 |
| static | 2 | ok | 180 | 180 | 100.00 | 89.41 | 0 | 20.1 | 180 | 8.9 | 89.4 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 18.8/20.6 | 60.7/70.3 | 1.00 | 167/1013 |
| translation | 1 | ok | 158 | 141 | 89.24 | 70.03 | 0 | 20.1 | 158 | 7.8 | 70.5 | 96.8 | 98.0 | 96.8 | 97.3 | 2.0 | 8 | 18.2/19.2 | 58.6/65.6 | 1.38 | 135/1061 |
| translation | 2 | ok | 163 | 154 | 94.48 | 76.55 | 0 | 20.1 | 164 | 8.2 | 77.0 | 97.2 | 97.8 | 97.2 | 97.4 | 2.2 | 4 | 18.4/19.3 | 59.4/66.1 | 1.38 | 146/1050 |
| rotation | 1 | ok | 128 | 51 | 39.84 | 25.33 | 0 | 20.1 | 127 | 6.3 | 38.7 | 78.4 | 98.2 | 78.4 | 86.2 | 1.3 | 128 | 18.0/19.2 | 58.6/65.2 | 1.04 | 127/1074 |
| rotation | 2 | ok | 120 | 45 | 37.50 | 22.34 | 0 | 20.1 | 119 | 5.9 | 39.2 | 77.5 | 98.3 | 77.5 | 85.3 | 1.0 | 139 | 18.1/19.2 | 58.3/64.3 | 1.06 | 127/1068 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 目标位置唯一/帧 | 指令唯一/帧 | 相位切换 |
|---|---|---|---|---|---|---|---|
| static | 1 | TRACKING:894（100%） | PnP + statistical mesh observable fit; mounting assumed:894 | 0 / - s | 24/894 | 34/894 | - |
| static | 2 | TRACKING:1013（100%） | PnP + statistical mesh observable fit; mounting assumed:1013 | 0 / - s | 1/1013 | 1/1013 | - |
| translation | 1 | TRACKING:1032（97%）, TEMP_LOST:21（2%）, DETECTING:8（1%） | PnP + statistical mesh observable fit; mounting assumed:1032, mesh observable refinement rejected:21, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:8 | 16 / 0.02 s | 1028/1061 | 1015/1027 | TRACKING->TEMP_LOST:16, TEMP_LOST->TRACKING:16, TRACKING->DETECTING:7, DETECTING->TRACKING:7 |
| translation | 2 | TRACKING:1023（97%）, TEMP_LOST:23（2%）, DETECTING:4（0%） | PnP + statistical mesh observable fit; mounting assumed:1023, mesh observable refinement rejected:23, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:4 | 16 / 0.02 s | 1019/1050 | 1006/1021 | TRACKING->TEMP_LOST:16, TEMP_LOST->TRACKING:16, TRACKING->DETECTING:2, DETECTING->TRACKING:2 |
| rotation | 1 | TRACKING:926（86%）, DETECTING:129（12%）, TEMP_LOST:14（1%）, LOST:5（0%） | PnP + statistical mesh observable fit; mounting assumed:930, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:93, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:32, mesh observable refinement rejected:14, no associated detection:5 | 12 / 0.02 s | 1051/1069 | 805/842 | DETECTING->TRACKING:95, TRACKING->DETECTING:89, TRACKING->TEMP_LOST:12, TEMP_LOST->TRACKING:9, LOST->DETECTING:4, TEMP_LOST->DETECTING:3, TRACKING->LOST:3, DETECTING->LOST:1 |
| rotation | 2 | TRACKING:911（85%）, DETECTING:139（13%）, TEMP_LOST:11（1%）, LOST:7（1%） | PnP + statistical mesh observable fit; mounting assumed:916, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:93, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:41, mesh observable refinement rejected:15, no associated detection:3 | 8 / 0.03 s | 1048/1061 | 781/828 | DETECTING->TRACKING:96, TRACKING->DETECTING:90, TRACKING->TEMP_LOST:8, TEMP_LOST->TRACKING:6, LOST->DETECTING:5, TRACKING->LOST:4, TEMP_LOST->DETECTING:2, DETECTING->LOST:1 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 894 | -0.06/18.55/-4.23 | 19.02 | 0.00/0.00 | -0.03/0.03 | -1.11/1.11 |
| static | 2 | 1013 | -0.06/18.55/-4.23 | 19.02 | 0.00/0.00 | -0.03/0.03 | -1.11/1.11 |
| translation | 1 | 1040 | -0.20/15.37/-4.47 | 16.01 | 2.48/3.76 | 0.03/2.83 | -1.12/1.15 |
| translation | 2 | 1027 | 0.06/15.33/-4.47 | 15.97 | 2.56/3.60 | -0.05/2.70 | -1.12/1.14 |
| rotation | 1 | 1055 | 0.39/3.23/-5.48 | 6.37 | 11.17/15.43 | -1.42/3.54 | -1.15/1.20 |
| rotation | 2 | 1050 | 0.34/3.43/-5.49 | 6.48 | 11.17/15.55 | -1.45/3.65 | -1.15/1.21 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 181 | 181 | 0 | 0 | 0 | 0 | 0 | 4.3 | 0.0 | 0/0/0 | 0 | 0 | 181 | 89.9 | 100.0 |
| static | 2 | 180 | 180 | 0 | 0 | 0 | 0 | 0 | 4.3 | 0.0 | 0/0/0 | 0 | 0 | 180 | 89.4 | 100.0 |
| translation | 1 | 158 | 141 | 16 | 1 | 0 | 0 | 0 | 4.2 | 4.4 | 1/6/10 | 0 | 1 | 142 | 70.5 | 89.2 |
| translation | 2 | 164 | 155 | 9 | 0 | 0 | 0 | 0 | 4.2 | 4.2 | 1/6/2 | 0 | 1 | 155 | 77.0 | 94.5 |
| rotation | 1 | 127 | 51 | 20 | 5 | 51 | 0 | 0 | 4.2 | 4.0 | 27/21/28 | 27 | 27 | 78 | 38.7 | 60.9 |
| rotation | 2 | 119 | 44 | 21 | 3 | 51 | 0 | 0 | 3.8 | 4.8 | 30/26/19 | 34 | 34 | 79 | 39.2 | 65.8 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1158 | 100.0 | 100.0 | 100.0 | 99.8 | unsettled:2 | measured_pitch_lag:2 | 0.016/0.007/0.05（simulation.yaml） |
| static | 2 | 1181 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.016/0.007/0.05（simulation.yaml） |
| translation | 1 | 1196 | 97.1 | 97.1 | 97.1 | 64.6 | unsettled:370, no_previous_command:18 | measured_yaw_lag:359, measured_pitch_lag:67, command_yaw_jump:20 | 0.016/0.007/0.05（simulation.yaml） |
| translation | 2 | 1197 | 97.2 | 97.2 | 97.2 | 72.8 | unsettled:276, no_previous_command:16 | measured_yaw_lag:270, measured_pitch_lag:32, command_yaw_jump:6 | 0.016/0.007/0.05（simulation.yaml） |
| rotation | 1 | 1203 | 78.2 | 78.2 | 78.2 | 41.3 | unsettled:358, no_previous_command:86 | measured_yaw_lag:339, command_yaw_jump:21, measured_pitch_lag:66 | 0.016/0.007/0.05（simulation.yaml） |
| rotation | 2 | 1195 | 77.6 | 77.6 | 77.6 | 36.2 | unsettled:406, no_previous_command:88 | measured_yaw_lag:379, command_yaw_jump:20, measured_pitch_lag:63 | 0.016/0.007/0.05（simulation.yaml） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| static | 2 | 89.89 / 89.65±0.24 | 89.89 / 89.65 | 100.00 / 100.00±0.00 | 100.0 | 100.0 | 361/361 | 0 |
| translation | 2 | 76.55 / 73.29±3.26 | 77.05 / 73.79 | 94.48 / 91.86±2.62 | 91.9 | 97.0 | 295/321 | 0 |
| rotation | 2 | 25.33 / 23.84±1.49 | 39.23 / 38.98 | 39.84 / 38.67±1.17 | 63.4 | 78.0 | 96/248 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
