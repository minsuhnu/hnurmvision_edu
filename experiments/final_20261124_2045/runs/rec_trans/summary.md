# 闭环运行分析：rec_trans

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans
- 命令：experiments/bench.py --out experiments/final_20261124_2045/runs/rec_trans --scenes translation,static --seconds 20 --attempts 1 --binary /home/minsu/RM/frozen/final_20261124_2045/training --tracking /home/minsu/RM/frozen/final_20261124_2045/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/final_20261124_2045/configs/simulation.yaml --record --lock
- 靶距：3.0 m（targets_x=-8.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 7286.305（armor_impact_minimisation；残差 5.1 cm）
- 发射角约定（launch 记录拟合）：yaw +-0.02°，pitch +27.43°（std 0.25°）；弹速 25.0 m/s

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 168 | 163 | 97.02 | 80.95 | 0 | 20.1 | 168 | 8.3 | 80.9 | 99.9 | 99.9 | 99.9 | 99.9 | 0.1 | 0 | 19.2/20.5 | 61.5/70.3 | 1.04 | 183/1004 |
| translation | 1 | ok | 156 | 142 | 91.03 | 70.53 | 0 | 20.1 | 156 | 7.7 | 72.5 | 97.5 | 98.2 | 97.5 | 97.8 | 1.8 | 4 | 19.8/21.7 | 63.3/73.0 | 1.39 | 199/971 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 目标位置唯一/帧 | 指令唯一/帧 | 相位切换 |
|---|---|---|---|---|---|---|---|
| static | 1 | TRACKING:1003（100%）, TEMP_LOST:1（0%） | PnP + statistical mesh observable fit; mounting assumed:1003, mesh observable refinement rejected:1 | 1 / 0.02 s | 605/1004 | 635/1003 | TRACKING->TEMP_LOST:1, TEMP_LOST->TRACKING:1 |
| translation | 1 | TRACKING:950（98%）, TEMP_LOST:17（2%）, DETECTING:4（0%） | PnP + statistical mesh observable fit; mounting assumed:950, mesh observable refinement rejected:17, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:4 | 14 / 0.02 s | 947/971 | 933/947 | TRACKING->TEMP_LOST:14, TEMP_LOST->TRACKING:14, TRACKING->DETECTING:4, DETECTING->TRACKING:4 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 1003 | -0.07/16.89/-4.36 | 17.44 | 0.94/1.75 | -0.03/0.31 | -1.12/1.19 |
| translation | 1 | 954 | -0.13/15.34/-4.48 | 15.98 | 2.55/3.65 | -0.02/2.81 | -1.12/1.15 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 168 | 163 | 5 | 0 | 0 | 0 | 0 | 4.2 | 2.6 | 2/3/0 | 0 | 0 | 163 | 80.9 | 97.0 |
| translation | 1 | 156 | 142 | 14 | 0 | 0 | 0 | 0 | 4.2 | 4.6 | 2/7/5 | 0 | 4 | 146 | 72.5 | 91.0 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1188 | 99.8 | 99.8 | 99.8 | 76.3 | unsettled:279, no_previous_command:1 | measured_yaw_lag:5, measured_pitch_lag:278 | 0.016/0.007/0.05（simulation.yaml） |
| translation | 1 | 1171 | 97.4 | 97.4 | 97.4 | 69.1 | unsettled:314, no_previous_command:18 | measured_yaw_lag:276, measured_pitch_lag:87, command_yaw_jump:8 | 0.016/0.007/0.05（simulation.yaml） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| static | 1 | 80.95 / 80.95±0.00 | 80.95 / 80.95 | 97.02 / 97.02±0.00 | 97.0 | 99.9 | 163/168 | 0 |
| translation | 1 | 70.53 / 70.53±0.00 | 72.52 / 72.52 | 91.03 / 91.03±0.00 | 91.0 | 97.5 | 142/156 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
