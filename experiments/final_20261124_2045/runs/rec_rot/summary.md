# 闭环运行分析：rec_rot

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot
- 命令：experiments/bench.py --out experiments/final_20261124_2045/runs/rec_rot --scenes rotation --seconds 20 --attempts 1 --binary /home/minsu/RM/frozen/final_20261124_2045/training --tracking /home/minsu/RM/frozen/final_20261124_2045/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/final_20261124_2045/configs/simulation.yaml --record --lock
- 靶距：3.0 m（targets_x=-8.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 7198.101（armor_impact_minimisation；残差 4.9 cm）
- 发射角约定（launch 记录拟合）：yaw +0.28°，pitch +27.31°（std 0.46°）；弹速 25.0 m/s

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| rotation | 1 | ok | 118 | 52 | 44.07 | 25.82 | 0 | 20.1 | 118 | 5.9 | 39.2 | 81.9 | 98.3 | 81.9 | 87.2 | 1.3 | 103 | 19.9/27.5 | 64.7/77.3 | 1.04 | 196/945 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 目标位置唯一/帧 | 指令唯一/帧 | 相位切换 |
|---|---|---|---|---|---|---|---|
| rotation | 1 | TRACKING:824（87%）, DETECTING:105（11%）, TEMP_LOST:12（1%）, LOST:4（0%） | PnP + statistical mesh observable fit; mounting assumed:827, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:77, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:25, mesh observable refinement rejected:15, no associated detection:1 | 9 / 0.03 s | 926/941 | 752/774 | DETECTING->TRACKING:76, TRACKING->DETECTING:73, TRACKING->TEMP_LOST:9, TEMP_LOST->TRACKING:7, LOST->DETECTING:3, TEMP_LOST->DETECTING:2, DETECTING->LOST:2, TRACKING->LOST:1 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| rotation | 1 | 929 | 0.22/4.05/-5.50 | 6.83 | 10.71/15.69 | -1.22/3.28 | -1.15/1.21 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| rotation | 1 | 118 | 52 | 16 | 3 | 47 | 0 | 0 | 3.8 | 5.6 | 17/27/22 | 27 | 28 | 79 | 39.2 | 66.9 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| rotation | 1 | 1141 | 81.7 | 81.7 | 81.7 | 36.0 | unsettled:445, no_previous_command:76 | measured_yaw_lag:424, command_yaw_jump:39, measured_pitch_lag:85 | 0.016/0.007/0.05（simulation.yaml） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| rotation | 1 | 25.82 / 25.82±0.00 | 39.23 / 39.23 | 44.07 / 44.07±0.00 | 66.9 | 81.9 | 52/118 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
