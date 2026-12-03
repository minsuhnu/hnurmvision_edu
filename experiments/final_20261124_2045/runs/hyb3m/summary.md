# 闭环运行分析：hyb3m

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m
- 命令：experiments/bench.py --out experiments/final_20261124_2045/runs/hyb3m --scenes static,translation,rotation --seconds 20 --attempts 2 --binary /home/minsu/RM/frozen/final_20261124_2045/training --tracking /home/minsu/RM/frozen/final_20261124_2045/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/final_20261124_2045/configs/simulation.yaml --detector hybrid --lock
- 靶距：3.0 m（targets_x=-8.0 m，观察者 x=-11 m），检测后端：hybrid，每窗口 20.0 s
- 构建/tracking sha256：{"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 6862.382（armor_impact_minimisation；残差 5.0 cm）
- 发射角约定（launch 记录拟合）：yaw +-0.02°，pitch +27.47°（std 0.17°）；弹速 25.0 m/s

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 178 | 178 | 100.00 | 88.41 | 0 | 20.1 | 178 | 8.8 | 88.4 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 19.6/23.2 | 62.5/74.9 | 1.02 | 183/904 |
| static | 2 | ok | 181 | 181 | 100.00 | 89.98 | 0 | 20.1 | 180 | 8.9 | 90.0 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 18.7/21.3 | 59.4/70.1 | 1.00 | 148/1003 |
| translation | 1 | ok | 171 | 168 | 98.25 | 83.51 | 0 | 20.1 | 171 | 8.5 | 83.5 | 99.5 | 99.7 | 99.5 | 99.6 | 0.3 | 1 | 17.3/25.2 | 56.6/73.3 | 1.36 | 224/953 |
| translation | 2 | ok | 169 | 166 | 98.22 | 82.44 | 0 | 20.1 | 168 | 8.3 | 82.4 | 99.0 | 99.0 | 99.0 | 99.0 | 1.0 | 0 | 18.8/30.3 | 60.4/80.0 | 1.34 | 247/886 |
| rotation | 1 | ok | 127 | 59 | 46.46 | 29.30 | 0 | 20.1 | 127 | 6.3 | 43.2 | 81.1 | 98.8 | 81.1 | 86.4 | 0.9 | 106 | 19.3/29.8 | 64.3/82.4 | 1.03 | 228/852 |
| rotation | 2 | ok | 128 | 53 | 41.41 | 26.32 | 0 | 20.1 | 129 | 6.4 | 45.2 | 81.2 | 98.2 | 81.2 | 86.3 | 1.3 | 103 | 19.3/29.3 | 63.8/79.9 | 1.03 | 211/878 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 目标位置唯一/帧 | 指令唯一/帧 | 相位切换 |
|---|---|---|---|---|---|---|---|
| static | 1 | TRACKING:904（100%） | PnP + statistical mesh observable fit; mounting assumed:904 | 0 / - s | 141/904 | 197/904 | - |
| static | 2 | TRACKING:1003（100%） | PnP + statistical mesh observable fit; mounting assumed:1003 | 0 / - s | 1/1003 | 1/1003 | - |
| translation | 1 | TRACKING:949（100%）, TEMP_LOST:3（0%）, DETECTING:1（0%） | PnP + statistical mesh observable fit; mounting assumed:949, mesh observable refinement rejected:3, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:1 | 3 / 0.03 s | 938/953 | 935/948 | TRACKING->TEMP_LOST:3, TEMP_LOST->TRACKING:3, TRACKING->DETECTING:1, DETECTING->TRACKING:1 |
| translation | 2 | TRACKING:877（99%）, TEMP_LOST:9（1%） | PnP + statistical mesh observable fit; mounting assumed:877, mesh observable refinement rejected:9 | 5 / 0.03 s | 866/886 | 864/877 | TRACKING->TEMP_LOST:5, TEMP_LOST->TRACKING:5 |
| rotation | 1 | TRACKING:736（86%）, DETECTING:106（12%）, TEMP_LOST:8（1%）, LOST:2（0%） | PnP + statistical mesh observable fit; mounting assumed:738, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:90, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:14, mesh observable refinement rejected:9, no associated detection:1 | 8 / 0.03 s | 839/850 | 666/691 | DETECTING->TRACKING:81, TRACKING->DETECTING:75, TRACKING->TEMP_LOST:8, TEMP_LOST->DETECTING:4, TEMP_LOST->TRACKING:4, TRACKING->LOST:2, LOST->DETECTING:2 |
| rotation | 2 | TRACKING:758（86%）, DETECTING:104（12%）, TEMP_LOST:11（1%）, LOST:5（1%） | PnP + statistical mesh observable fit; mounting assumed:761, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:88, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:13, mesh observable refinement rejected:12, no associated detection:4 | 10 / 0.02 s | 859/873 | 696/713 | DETECTING->TRACKING:74, TRACKING->DETECTING:69, TRACKING->TEMP_LOST:10, TEMP_LOST->TRACKING:6, TEMP_LOST->DETECTING:4, LOST->DETECTING:3, DETECTING->LOST:2, TRACKING->LOST:1 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 904 | -0.12/16.04/-4.41 | 16.64 | 0.00/1.03 | -0.05/0.10 | -1.12/1.12 |
| static | 2 | 1003 | -0.12/16.04/-4.41 | 16.64 | 0.00/0.00 | -0.05/0.05 | -1.12/1.12 |
| translation | 1 | 950 | -0.17/15.40/-4.47 | 16.04 | 2.59/3.47 | -0.09/2.64 | -1.12/1.14 |
| translation | 2 | 877 | -0.23/15.36/-4.48 | 16.00 | 2.54/3.46 | -0.15/2.70 | -1.12/1.13 |
| rotation | 1 | 842 | 0.36/4.74/-5.41 | 7.20 | 10.38/16.16 | -1.44/3.41 | -1.15/1.20 |
| rotation | 2 | 862 | 0.38/4.25/-5.45 | 6.93 | 10.61/15.74 | -1.40/3.19 | -1.15/1.20 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 178 | 178 | 0 | 0 | 0 | 0 | 0 | 4.2 | 0.7 | 0/0/0 | 0 | 0 | 178 | 88.4 | 100.0 |
| static | 2 | 180 | 180 | 0 | 0 | 0 | 0 | 0 | 4.2 | 0.0 | 0/0/0 | 0 | 0 | 181 | 90.0 | 100.0 |
| translation | 1 | 171 | 168 | 3 | 0 | 0 | 0 | 0 | 4.3 | 3.7 | 0/3/0 | 0 | 0 | 168 | 83.5 | 98.2 |
| translation | 2 | 168 | 165 | 3 | 0 | 0 | 0 | 0 | 4.3 | 3.9 | 0/3/0 | 0 | 0 | 166 | 82.4 | 98.2 |
| rotation | 1 | 127 | 59 | 14 | 6 | 48 | 0 | 0 | 3.9 | 4.3 | 28/17/23 | 28 | 30 | 87 | 43.2 | 68.5 |
| rotation | 2 | 129 | 53 | 12 | 8 | 56 | 0 | 0 | 4.1 | 5.4 | 30/27/19 | 38 | 41 | 91 | 45.2 | 71.1 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1087 | 99.5 | 99.5 | 99.5 | 99.3 | no_previous_command:3 | - | 0.016/0.007/0.05（simulation.yaml） |
| static | 2 | 1151 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.016/0.007/0.05（simulation.yaml） |
| translation | 1 | 1179 | 99.2 | 99.2 | 99.2 | 80.7 | unsettled:212, no_previous_command:5 | measured_yaw_lag:202, measured_pitch_lag:17, command_yaw_jump:4 | 0.016/0.007/0.05（simulation.yaml） |
| translation | 2 | 1133 | 98.4 | 98.4 | 98.4 | 79.4 | unsettled:209, no_previous_command:6 | measured_yaw_lag:205, measured_pitch_lag:4 | 0.016/0.007/0.05（simulation.yaml） |
| rotation | 1 | 1080 | 79.5 | 79.5 | 79.5 | 41.7 | no_previous_command:74, unsettled:335 | measured_yaw_lag:327, measured_pitch_lag:20, command_yaw_jump:30 | 0.016/0.007/0.05（simulation.yaml） |
| rotation | 2 | 1092 | 81.0 | 81.0 | 81.0 | 43.3 | unsettled:335, no_previous_command:76 | measured_yaw_lag:331, measured_pitch_lag:41, command_yaw_jump:32 | 0.016/0.007/0.05（simulation.yaml） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| static | 2 | 89.98 / 89.20±0.78 | 89.98 / 89.20 | 100.00 / 100.00±0.00 | 100.0 | 100.0 | 359/359 | 0 |
| translation | 2 | 83.51 / 82.98±0.53 | 83.51 / 82.98 | 98.25 / 98.24±0.01 | 98.2 | 99.2 | 334/340 | 0 |
| rotation | 2 | 29.30 / 27.81±1.49 | 45.19 / 44.20 | 46.46 / 43.93±2.53 | 69.8 | 81.2 | 112/255 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
