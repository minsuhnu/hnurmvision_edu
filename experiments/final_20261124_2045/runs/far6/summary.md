# 闭环运行分析：far6

- 运行目录：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6
- 命令：experiments/bench.py --out experiments/final_20261124_2045/runs/far6 --scenes static --seconds 20 --attempts 2 --binary /home/minsu/RM/frozen/final_20261124_2045/training --tracking /home/minsu/RM/frozen/final_20261124_2045/configs/lesson05_tracking.yaml --sim-yaml /home/minsu/RM/frozen/final_20261124_2045/configs/simulation.yaml --sim-set training.targets_x=-5.0 --lock
- 靶距：6.0 m（targets_x=-5.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 7346.523（last_tf_stamp-last_diag (unrefined)；残差 - cm）
- 发射角约定（launch 记录拟合）：yaw +0.02°，pitch +22.35°（std 0.18°）；弹速 25.0 m/s

**告警：**
- no Armor impacts on a moving target; simulator-clock offset kept at the coarse estimate - per-shot GT distance analysis is unreliable, terminal-impact kinds remain valid

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 144 | 141 | 97.92 | 67.95 | 0 | 20.7 | 139 | 6.7 | 68.0 | 75.3 | 77.5 | 75.3 | 76.1 | 20.7 | 10 | 18.4/21.1 | 56.9/66.8 | 0.96 | 143/1055 |
| static | 2 | invalid_score_window | 216 | 214 | 99.07 | 89.36 | 0 | 23.9 | 182 | 7.6 | 89.4 | 100.0 | 100.0 | 100.0 | 100.0 | - | 0 | 16.8/18.3 | 55.7/61.8 | 1.01 | 63/1140 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 目标位置唯一/帧 | 指令唯一/帧 | 相位切换 |
|---|---|---|---|---|---|---|---|
| static | 1 | TRACKING:803（76%）, TEMP_LOST:218（21%）, LOST:19（2%）, DETECTING:15（1%） | PnP + statistical mesh observable fit; mounting assumed:808, no associated detection:237, reacquire:association; PnP + statistical mesh observable fit; mounting assumed:9, reacquire:innovation; PnP + statistical mesh observable fit; mounting assumed:1 | 70 / 0.05 s | 320/1036 | 365/794 | TRACKING->TEMP_LOST:70, TEMP_LOST->TRACKING:66, DETECTING->TRACKING:10, TRACKING->DETECTING:6, DETECTING->LOST:5, LOST->DETECTING:5, TEMP_LOST->DETECTING:4 |
| static | 2 | TRACKING:1140（100%） | PnP + statistical mesh observable fit; mounting assumed:1140 | 0 / - s | 1/1140 | 1/1140 | - |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 818 | 0.02/15.26/-4.99 | 16.06 | 3.54/9.07 | 0.02/0.14 | -0.60/0.63 |
| static | 2 | 1140 | 0.02/15.53/-5.10 | 16.35 | 0.00/0.00 | 0.02/0.02 | -0.61/0.61 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 | 上界DPS | 含QF命中率% |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 139 | 137 | 1 | 1 | 0 | 0 | 0 | 3.7 | 2.5 | 0/0/2 | 0 | 0 | 141 | 68.0 | 97.9 |
| static | 2 | 182 | 182 | 0 | 0 | 0 | 0 | 0 | 3.7 | 0.0 | 0/0/0 | 0 | 0 | 214 | 89.4 | 99.1 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1197 | 74.8 | 74.8 | 74.8 | 60.4 | no_previous_command:69, unsettled:103 | measured_pitch_lag:103, measured_yaw_lag:7 | 0.016/0.007/0.05（simulation.yaml） |
| static | 2 | 1203 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.016/0.007/0.05（simulation.yaml） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |
|---|---|---|---|---|---|---|---|---|
| static | 1 | 67.95 / 67.95±0.00 | 67.95 / 67.95 | 97.92 / 97.92±0.00 | 97.9 | 75.3 | 141/144 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
