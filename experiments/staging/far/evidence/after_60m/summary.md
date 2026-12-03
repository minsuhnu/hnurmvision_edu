# 闭环运行分析：far_fix_60

- 运行目录：/tmp/runs/far_fix_60
- 命令：experiments/bench.py --out /tmp/runs/far_fix_60 --binary /home/minsu/RM/work-far/build-exp/training --lock --sim-yaml /tmp/sim_B_cam2muzzle.yaml --scenes static --seconds 20 --attempts 2 --sim-set training.targets_x=-5.0
- 靶距：6.0 m（targets_x=-5.0 m，观察者 x=-11 m），检测后端：opencv，每窗口 20.0 s
- 构建/tracking sha256：{"training": "12357d7bf716", "lesson05_tracking.yaml": "e394e7d0dd58"}
- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ 5508.621（armor_impact_minimisation；残差 4.2 cm）
- 发射角约定（launch 记录拟合）：yaw +-0.00°，pitch +22.38°（std 0.87°）；弹速 25.0 m/s

**告警：**
- could not fully reproduce settled flag (agreement 0.931); fire gate breakdown is approximate
- could not fully reproduce settled flag (agreement 0.912); fire gate breakdown is approximate

## 1. 分数与覆盖率

| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | ok | 107 | 79 | 73.83 | 39.24 | 0 | 20.1 | 106 | 90.1 | 90.1 | 90.1 | 90.1 | 9.9 | 18.4/19.6 | 58.8/66.1 | 1.32 | 133/1064 |
| static | 2 | ok | 107 | 67 | 62.62 | 33.28 | 0 | 20.1 | 107 | 91.0 | 91.0 | 91.0 | 91.0 | 9.0 | 18.4/19.6 | 59.0/66.2 | 1.33 | 136/1061 |

## 2. 跟踪相位与 diagnostic 分布

| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | 相位切换 |
|---|---|---|---|---|---|
| static | 1 | TRACKING:959（90%）, TEMP_LOST:105（10%） | PnP + statistical mesh observable fit; mounting assumed:959, position/velocity innovation rejected:77, no associated detection:28 | 93 / 0.02 s | TRACKING->TEMP_LOST:93, TEMP_LOST->TRACKING:93 |
| static | 2 | TRACKING:965（91%）, TEMP_LOST:96（9%） | PnP + statistical mesh observable fit; mounting assumed:965, position/velocity innovation rejected:75, no associated detection:21 | 86 / 0.02 s | TRACKING->TEMP_LOST:86, TEMP_LOST->TRACKING:86 |

## 3. GT 关联（aim 位置/指令角 vs /tf 真值）

| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | yaw err median/p90 (°) | pitch err median/p90 (°) |
|---|---|---|---|---|---|---|---|
| static | 1 | 959 | 0.04/14.72/-5.01 | 15.55 | 3.77/9.14 | 0.00/1.32 | 0.16/1.46 |
| static | 2 | 965 | 0.04/14.77/-5.06 | 15.61 | 4.01/8.97 | 0.00/1.71 | 0.20/1.27 |

位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。pitch 误差 = (指令 pitch - 发射角约定偏移) - 弹道所需仰角（含下坠补偿工程角）。运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。

## 4. 弹道分类与可转化命中上界

| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | 弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | 归零上界命中 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 106 | 76 | 27 | 3 | 0 | 0 | 0 | 3.3 | 6.3 | 0/15/15 | 0 | 9 | 85 |
| static | 2 | 107 | 68 | 37 | 2 | 0 | 0 | 0 | 3.5 | 5.5 | 0/11/28 | 0 | 7 | 75 |

距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。

## 5. 开火门控（io.jsonl 写帧）

| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | 拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |
|---|---|---|---|---|---|---|---|---|---|
| static | 1 | 1199 | 89.2 | 89.2 | 89.2 | 32.4 | no_previous_command:83, unsettled:598 | measured_pitch_lag:432, unexplained:46, measured_yaw_lag:296, command_pitch_jump:12, command_yaw_jump:15 | 0.01/0.0/0.05（inferred from io.jsonl） |
| static | 2 | 1198 | 90.4 | 90.4 | 90.4 | 31.5 | unsettled:628, no_previous_command:78 | measured_pitch_lag:379, unexplained:62, measured_yaw_lag:359 | 0.01/0.0/0.05（inferred from io.jsonl） |

## 6. 按场景汇总

| 场景 | attempts(ok) | DPS best/mean±std | acc% best/mean±std | hits/shots | off |
|---|---|---|---|---|---|
| static | 2 | 39.24 / 36.26±2.98 | 73.83 / 68.22±5.61 | 146/214 | 0 |

---

生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。
