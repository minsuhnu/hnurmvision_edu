# 闭环运行分析：far6b

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b
- 命令：experiments/bench.py --out experiments/final_20261124_2045/runs/far6b --scenes static --seconds 20 --attempts 2 --binary /home/minsu/RM/frozen/final_20261124_2045/training --tracking /home/minsu/RM/frozen/final_20261124_2045/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/final_20261124_2045/configs/simulation.yaml --sim-set training.targets_x=-5.0 --lock
- 靶距：6.0 m（targets_x=-5.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 7687.470（last_tf_stamp-last_diag (unrefined)；残差 - cm）
- 发射角约定（launch 记录拟合）：yaw +0.02°，pitch +22.33°（std 0.37°）；弹速 25.0 m/s

**告警：**
- no Armor impacts on a moving target; simulator-clock offset kept at the coarse estimate - per-shot GT distance analysis is unreliable, terminal-impact kinds remain valid

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 137 | 124 | 90.51 | 61.59 | 0 | 20.1 | 137 | 6.8 | 62.1 | 69.1 | 73.1 | 69.1 | 70.6 | 24.8 | 21 | 17.9/19.6 | 54.5/64.1 | 0.86 | 93/1109 |
| static | 2 | ok | 148 | 140 | 94.59 | 69.52 | 0 | 20.1 | 148 | 7.3 | 69.5 | 75.8 | 77.9 | 75.8 | 76.6 | 21.7 | 13 | 18.3/20.0 | 55.9/66.0 | 0.89 | 115/1084 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 目标位置唯一/帧 | 指令唯一/帧 | 相位切换 |
|---|---|---|---|---|---|---|---|
| static | 1 | TRACKING:783（71%）, TEMP_LOST:275（25%）, DETECTING:28（3%）, LOST:23（2%） | PnP + statistical mesh observable fit; mounting assumed:790, no associated detection:298, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:12, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:9 | 93 / 0.05 s | 421/1086 | 451/766 | TRACKING->TEMP_LOST:93, TEMP_LOST->TRACKING:89, DETECTING->TRACKING:18, TRACKING->DETECTING:14, DETECTING->LOST:7, LOST->DETECTING:7, TEMP_LOST->DETECTING:4 |
| static | 2 | TRACKING:830（77%）, TEMP_LOST:235（22%）, DETECTING:14（1%）, LOST:5（0%） | PnP + statistical mesh observable fit; mounting assumed:831, no associated detection:240, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:10, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:3 | 76 / 0.05 s | 327/1079 | 366/822 | TRACKING->TEMP_LOST:76, TEMP_LOST->TRACKING:75, DETECTING->TRACKING:9, TRACKING->DETECTING:7, TEMP_LOST->DETECTING:2, DETECTING->LOST:1, LOST->DETECTING:1 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 811 | 0.03/14.46/-5.06 | 15.32 | 3.26/9.09 | 0.02/0.24 | -0.60/0.63 |
| static | 2 | 844 | 0.04/15.81/-4.95 | 16.57 | 1.43/8.48 | 0.02/0.20 | -0.60/0.62 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 137 | 124 | 12 | 1 | 0 | 0 | 0 | 3.7 | 4.1 | 1/8/4 | 0 | 1 | 125 | 62.1 | 90.5 |
| static | 2 | 148 | 140 | 7 | 1 | 0 | 0 | 0 | 3.7 | 3.0 | 0/5/3 | 0 | 0 | 140 | 69.5 | 94.6 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1203 | 67.4 | 67.4 | 67.4 | 51.9 | no_previous_command:93, unsettled:94 | measured_pitch_lag:92, measured_yaw_lag:11 | 0.016/0.007/0.05（simulation.yaml） |
| static | 2 | 1201 | 74.4 | 74.4 | 74.4 | 62.0 | no_previous_command:75, unsettled:74 | measured_pitch_lag:74, measured_yaw_lag:9, command_pitch_jump:3 | 0.016/0.007/0.05（simulation.yaml） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| static | 2 | 69.52 / 65.55±3.97 | 69.52 / 65.80 | 94.59 / 92.55±2.04 | 92.6 | 72.5 | 264/285 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
