# 闭环运行分析：far_fix_30

- 运行目录：/tmp/runs/far_fix_30
- 命令：experiments/bench.py --out /tmp/runs/far_fix_30 --binary /home/minsu/RM/work-far/build-exp/training --lock --sim-yaml /tmp/sim_B_cam2muzzle.yaml --scenes static,translation,rotation --seconds 20 --attempts 2
- 靶距：3.0 m（targets_x=-8.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "12357d7bf716", "lesson05_tracking.yaml": "e394e7d0dd58"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 5880.738（armor_impact_minimisation；残差 4.5 cm）
- 发射角约定（launch 记录拟合）：yaw +-0.03°，pitch +27.47°（std 0.64°）；弹速 25.0 m/s

**告警：**
- could not fully reproduce settled flag (agreement 0.909); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.870); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.941); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.931); fire gate breakdown is approximate

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 179 | 179 | 100.00 | 88.91 | 0 | 20.1 | 179 | 100.0 | 100.0 | 100.0 | 100.0 | - | 20.1/21.5 | 65.0/76.5 | 1.03 | 177/970 |
| static | 2 | ok | 178 | 178 | 100.00 | 88.40 | 0 | 20.1 | 178 | 100.0 | 100.0 | 100.0 | 100.0 | - | 20.1/22.3 | 65.0/77.3 | 1.03 | 204/947 |
| translation | 1 | ok | 160 | 151 | 94.38 | 75.00 | 0 | 20.1 | 159 | 99.2 | 99.2 | 99.2 | 99.2 | 0.8 | 19.8/22.2 | 63.5/74.7 | 1.37 | 212/960 |
| translation | 2 | ok | 158 | 149 | 94.30 | 74.00 | 0 | 20.1 | 158 | 99.4 | 99.4 | 99.4 | 99.4 | 0.6 | 21.2/28.4 | 69.7/85.4 | 1.38 | 197/881 |
| rotation | 1 | ok | 69 | 32 | 46.38 | 15.89 | 0 | 20.1 | 70 | 47.8 | 54.0 | 47.8 | 47.8 | 45.3 | 21.0/34.0 | 64.8/88.4 | 1.14 | 145/895 |
| rotation | 2 | ok | 80 | 42 | 52.50 | 20.86 | 0 | 20.1 | 79 | 50.6 | 55.7 | 50.6 | 50.6 | 44.2 | 18.8/20.9 | 54.2/69.5 | 1.04 | 124/1044 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 相位切换 |
|---|---|---|---|---|---|
| static | 1 | TRACKING:970（100%） | PnP + statistical mesh observable fit; mounting assumed:970 | 0 / - s | - |
| static | 2 | TRACKING:947（100%） | PnP + statistical mesh observable fit; mounting assumed:947 | 0 / - s | - |
| translation | 1 | TRACKING:952（99%）, TEMP_LOST:8（1%） | PnP + statistical mesh observable fit; mounting assumed:952, mesh observable refinement rejected:8 | 6 / 0.03 s | TRACKING->TEMP_LOST:6, TEMP_LOST->TRACKING:6 |
| translation | 2 | TRACKING:876（99%）, TEMP_LOST:5（1%） | PnP + statistical mesh observable fit; mounting assumed:876, mesh observable refinement rejected:5 | 4 / 0.03 s | TRACKING->TEMP_LOST:4, TEMP_LOST->TRACKING:4 |
| rotation | 1 | TRACKING:428（48%）, TEMP_LOST:405（45%）, DETECTING:55（6%）, LOST:7（1%） | PnP + statistical mesh observable fit; mounting assumed:483, no associated detection:389, position/velocity innovation rejected:19, mesh observable refinement rejected:4 | 45 / 0.17 s | TRACKING->TEMP_LOST:45, DETECTING->TRACKING:25, TEMP_LOST->DETECTING:24, TEMP_LOST->TRACKING:21, LOST->DETECTING:5, DETECTING->LOST:4, TEMP_LOST->LOST:1 |
| rotation | 2 | TRACKING:528（51%）, TEMP_LOST:461（44%）, DETECTING:53（5%）, LOST:2（0%） | PnP + statistical mesh observable fit; mounting assumed:581, no associated detection:443, position/velocity innovation rejected:14, mesh observable refinement rejected:6 | 54 / 0.15 s | TRACKING->TEMP_LOST:54, TEMP_LOST->TRACKING:28, TEMP_LOST->DETECTING:25, DETECTING->TRACKING:25, DETECTING->LOST:2, LOST->DETECTING:2 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 970 | -0.10/15.27/-4.48 | 15.91 | 0.00/0.00 | -0.05/0.05 | 0.61/0.61 |
| static | 2 | 947 | -0.10/15.27/-4.48 | 15.91 | 0.00/0.00 | -0.05/0.05 | 0.61/0.61 |
| translation | 1 | 952 | 0.04/15.33/-4.47 | 15.96 | 2.62/3.46 | -0.06/2.66 | 0.54/0.66 |
| translation | 2 | 876 | -0.22/15.40/-4.46 | 16.03 | 2.58/3.52 | 0.05/2.66 | 0.55/0.64 |
| rotation | 1 | 483 | 0.72/9.93/-4.87 | 11.08 | 6.35/23.51 | -1.45/2.63 | 0.23/1.19 |
| rotation | 2 | 581 | 0.73/11.25/-4.87 | 12.28 | 4.86/20.95 | -1.33/2.06 | 0.42/0.62 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = (指令 pitch - 发射角约定偏移) - 弹道所需仰角（含下坠补偿工程角）。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 179 | 179 | 0 | 0 | 0 | 0 | 0 | 4.2 | 0.0 | 0/0/0 | 0 | 0 | 179 |
| static | 2 | 178 | 178 | 0 | 0 | 0 | 0 | 0 | 4.2 | 0.0 | 0/0/0 | 0 | 0 | 178 |
| translation | 1 | 159 | 151 | 7 | 1 | 0 | 0 | 0 | 4.2 | 3.7 | 5/2/1 | 0 | 3 | 154 |
| translation | 2 | 158 | 149 | 9 | 0 | 0 | 0 | 0 | 4.2 | 3.6 | 5/4/0 | 0 | 3 | 152 |
| rotation | 1 | 70 | 33 | 4 | 5 | 28 | 0 | 0 | 3.7 | 3.9 | 23/8/6 | 23 | 23 | 56 |
| rotation | 2 | 79 | 41 | 0 | 0 | 38 | 0 | 0 | 3.9 | 3.0 | 29/9/0 | 23 | 23 | 64 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1147 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.01/0.0/0.05（inferred from io.jsonl） |
| static | 2 | 1151 | 100.0 | 100.0 | 100.0 | 100.0 | - | - | 0.01/0.0/0.05（inferred from io.jsonl） |
| translation | 1 | 1172 | 99.4 | 99.4 | 99.4 | 69.8 | unsettled:342, no_previous_command:5 | measured_yaw_lag:269, measured_pitch_lag:30, unexplained:69 | 0.012/0.007/0.05（inferred from io.jsonl） |
| translation | 2 | 1079 | 99.4 | 99.4 | 99.4 | 66.5 | unsettled:349, no_previous_command:5 | unexplained:48, measured_yaw_lag:301 | 0.01/0.0/0.05（inferred from io.jsonl） |
| rotation | 1 | 1041 | 49.3 | 49.3 | 49.3 | 21.6 | no_previous_command:44, unsettled:244 | measured_yaw_lag:207, measured_pitch_lag:58, unexplained:17 | 0.01/0.0/0.05（inferred from io.jsonl） |
| rotation | 2 | 1169 | 52.3 | 52.3 | 52.3 | 27.8 | unsettled:239, no_previous_command:47 | measured_yaw_lag:224, unexplained:15 | 0.01/0.0/0.05（inferred from io.jsonl） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | acc% best/mean±std | hits/shots | off |
|---|---|---|---|---|---|
| static | 2 | 88.91 / 88.65±0.25 | 100.00 / 100.00±0.00 | 357/357 | 0 |
| translation | 2 | 75.00 / 74.50±0.50 | 94.38 / 94.34±0.04 | 300/318 | 0 |
| rotation | 2 | 20.86 / 18.38±2.48 | 52.50 / 49.44±3.06 | 74/149 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
