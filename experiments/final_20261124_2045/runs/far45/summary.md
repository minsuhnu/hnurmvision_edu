# 闭环运行分析：far45

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45
- 命令：experiments/bench.py --out experiments/final_20261124_2045/runs/far45 --scenes static --seconds 20 --attempts 2 --binary /home/minsu/RM/frozen/final_20261124_2045/training --tracking /home/minsu/RM/frozen/final_20261124_2045/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/final_20261124_2045/configs/simulation.yaml --sim-set training.targets_x=-6.5 --lock
- 靶距：4.5 m（targets_x=-6.5 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 7231.323（last_tf_stamp-last_diag (unrefined)；残差 - cm）
- 发射角约定（launch 记录拟合）：yaw +-0.00°，pitch +24.37°（std 0.18°）；弹速 25.0 m/s

**告警：**
- no Armor impacts on a moving target; simulator-clock offset kept at the coarse estimate - per-shot GT distance analysis is unreliable, terminal-impact kinds remain valid

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 178 | 173 | 97.19 | 85.91 | 0 | 20.1 | 178 | 8.8 | 85.9 | 99.7 | 99.7 | 99.7 | 99.7 | 0.3 | 0 | 18.1/19.2 | 58.2/64.4 | 1.02 | 144/1056 |
| static | 2 | ok | 178 | 178 | 100.00 | 88.49 | 0 | 20.1 | 178 | 8.8 | 88.5 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 18.0/18.8 | 58.3/64.4 | 1.01 | 133/1072 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 目标位置唯一/帧 | 指令唯一/帧 | 相位切换 |
|---|---|---|---|---|---|---|---|
| static | 1 | TRACKING:1053（100%）, TEMP_LOST:3（0%） | PnP + statistical mesh observable fit; mounting assumed:1053, no associated detection:3 | 2 / 0.02 s | 527/1056 | 463/1053 | TRACKING->TEMP_LOST:2, TEMP_LOST->TRACKING:2 |
| static | 2 | TRACKING:1072（100%） | PnP + statistical mesh observable fit; mounting assumed:1072 | 0 / - s | 1/1072 | 1/1072 | - |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 1053 | -0.08/10.60/-4.86 | 11.67 | 0.60/2.17 | -0.01/0.16 | -0.74/0.77 |
| static | 2 | 1072 | -0.09/10.60/-4.86 | 11.67 | 0.00/0.00 | -0.01/0.01 | -0.74/0.74 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 178 | 173 | 5 | 0 | 0 | 0 | 0 | 4.4 | 2.0 | 1/3/1 | 0 | 0 | 173 | 85.9 | 97.2 |
| static | 2 | 178 | 178 | 0 | 0 | 0 | 0 | 0 | 4.5 | 0.0 | 0/0/0 | 0 | 0 | 178 | 88.5 | 100.0 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1200 | 99.7 | 99.7 | 99.7 | 94.5 | unsettled:60, no_previous_command:2 | measured_pitch_lag:60, measured_yaw_lag:9 | 0.016/0.007/0.05（simulation.yaml） |
| static | 2 | 1205 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.016/0.007/0.05（simulation.yaml） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| static | 2 | 88.49 / 87.20±1.29 | 88.49 / 87.20 | 100.00 / 98.60±1.40 | 98.6 | 99.9 | 351/356 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
