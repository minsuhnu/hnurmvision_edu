# 闭环运行分析：far_base_45m

- 运行目录：/tmp/runs/far_base_45m
- 命令：experiments/bench.py --out /tmp/runs/far_base_45m --scenes static --seconds 20 --attempts 2 --binary /home/minsu/RM/work-far/build-exp/training --lock --sim-set training.targets_x=-6.5
- 靶距：4.5 m（targets_x=-6.5 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "2ebb84b6cfd6", "lesson05_tracking.yaml": "e394e7d0dd58"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 3481.724（armor_impact_minimisation；残差 3.8 cm）
- 发射角约定（launch 记录拟合）：yaw +-0.00°，pitch +27.06°（std 3.39°）；弹速 25.0 m/s

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 178 | 0 | 0.00 | 0.00 | 0 | 20.1 | 179 | 100.0 | 100.0 | 100.0 | 100.0 | - | 19.2/21.3 | 60.4/71.0 | 1.00 | 189/997 |
| static | 2 | ok | 179 | 1 | 0.56 | 0.50 | 0 | 20.1 | 173 | 100.0 | 100.0 | 100.0 | 100.0 | - | 18.9/20.2 | 59.7/67.7 | 1.04 | 168/1019 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 相位切换 |
|---|---|---|---|---|---|
| static | 1 | TRACKING:997（100%） | PnP + statistical mesh observable fit; mounting assumed:997 | 0 / - s | - |
| static | 2 | TRACKING:1019（100%） | PnP + statistical mesh observable fit; mounting assumed:1019 | 0 / - s | - |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 997 | -0.08/10.56/-14.61 | 18.03 | 0.00/0.00 | -0.01/0.01 | -0.93/0.93 |
| static | 2 | 1019 | -0.08/13.07/-14.61 | 19.60 | 2.50/6.07 | -0.01/0.04 | 0.81/7.82 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = (指令 pitch - 发射角约定偏移) - 弹道所需仰角（含下坠补偿工程角）。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 179 | 0 | 0 | 179 | 0 | 0 | 0 | 0.0 | 5.0 | 0/0/179 | 0 | 0 | 0 |
| static | 2 | 173 | 1 | 4 | 168 | 0 | 0 | 0 | 3.8 | 0.0 | 0/0/172 | 0 | 0 | 1 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1186 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.01/0.0/0.05（inferred from io.jsonl） |
| static | 2 | 1188 | 100.0 | 100.0 | 100.0 | 74.9 | unsettled:298 | measured_pitch_lag:298 | 0.01/0.0/0.05（inferred from io.jsonl） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | acc% best/mean±std | hits/shots | off |
|---|---|---|---|---|---|
| static | 2 | 0.50 / 0.25±0.25 | 0.56 / 0.28±0.28 | 1/357 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
