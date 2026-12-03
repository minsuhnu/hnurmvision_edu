# 基线矩阵：20261124_2001

每个 session 是一次独立的 bench.py 调用（新仿真器进程 + 新训练进程），同一 session 内每场景 2 attempts；表内全部为闭环计分面板口径。

## 0. session 清单

| session | 距离 m | 检测后端 | 每窗口 s | attempts | 二进制/tracking sha256 | 状态 |
|---|---|---|---|---|---|---|
| 3m_a | 3.0 | opencv | 20 | 2 | {"training": "c2d1d7a0789c", "lesson05_tracking.yaml": "e394e7d0dd58"} | ok |
| 3m_b | 3.0 | opencv | 20 | 2 | {"training": "c2d1d7a0789c", "lesson05_tracking.yaml": "e394e7d0dd58"} | ok |

## 1. 每 attempt 明细

| session | 场景 | # | shots | hits | acc% | DPS | 上界DPS | off | test_s | launch/s | control% | observed% | shootreq% | TRACK% | can_fire% | proc p50/p95 ms | age p50/p95 ms | launches |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3m_a | static | 1 | 178 | 178 | 100.00 | 88.41 | 88.4 | 0 | 20.1 | 8.8 | 100.0 | 100.0 | 100.0 | 100.0 | 100.0 | 19.8/21.2 | 65.3/75.4 | 178 |
| 3m_a | static | 2 | 178 | 178 | 100.00 | 88.42 | 88.4 | 0 | 20.1 | 8.9 | 100.0 | 100.0 | 100.0 | 100.0 | 100.0 | 19.1/28.6 | 61.8/76.8 | 179 |
| 3m_a | translation | 1 | 166 | 154 | 92.77 | 76.50 | 81.0 | 0 | 20.1 | 8.2 | 100.0 | 100.0 | 100.0 | 100.0 | 77.8 | 20.0/21.7 | 65.4/77.7 | 166 |
| 3m_a | translation | 2 | 164 | 150 | 91.46 | 74.50 | 80.0 | 0 | 20.1 | 8.1 | 100.0 | 100.0 | 100.0 | 100.0 | 73.5 | 18.8/20.3 | 60.8/70.3 | 164 |
| 3m_a | rotation | 1 | 78 | 33 | 42.31 | 16.41 | 25.9 | 0 | 20.1 | 3.9 | 49.9 | 55.7 | 49.9 | 49.9 | 26.6 | 17.9/20.4 | 54.4/69.1 | 78 |
| 3m_a | rotation | 2 | 77 | 37 | 48.05 | 18.38 | 34.3 | 0 | 20.1 | 3.9 | 52.3 | 57.9 | 52.3 | 52.3 | 24.4 | 17.6/18.9 | 51.1/63.5 | 78 |
| 3m_b | static | 1 | 180 | 180 | 100.00 | 89.41 | 89.4 | 0 | 20.1 | 8.9 | 100.0 | 100.0 | 100.0 | 100.0 | 100.0 | 19.8/23.4 | 63.6/74.3 | 180 |
| 3m_b | static | 2 | 179 | 179 | 100.00 | 88.99 | 89.0 | 0 | 20.1 | 8.9 | 100.0 | 100.0 | 100.0 | 100.0 | 99.8 | 19.9/33.0 | 64.1/81.2 | 179 |
| 3m_b | translation | 1 | 169 | 157 | 92.90 | 77.97 | 81.0 | 0 | 20.1 | 8.4 | 100.0 | 100.0 | 100.0 | 100.0 | 76.1 | 19.0/20.4 | 61.3/71.1 | 170 |
| 3m_b | translation | 2 | 164 | 153 | 93.29 | 76.05 | 79.0 | 0 | 20.1 | 8.2 | 100.0 | 100.0 | 100.0 | 100.0 | 76.0 | 19.7/21.3 | 63.9/76.6 | 165 |
| 3m_b | rotation | 1 | 83 | 36 | 43.37 | 17.88 | 32.8 | 0 | 20.1 | 4.1 | 51.3 | 56.7 | 51.3 | 51.3 | 28.6 | 18.7/20.7 | 56.1/71.9 | 83 |
| 3m_b | rotation | 2 | 84 | 38 | 45.24 | 18.87 | 29.8 | 0 | 20.1 | 4.2 | 52.7 | 57.9 | 52.7 | 52.7 | 27.3 | 17.8/19.7 | 52.5/65.7 | 85 |

## 2. 每场景汇总（跨 attempt / 跨 session 方差）

| 场景 | session | attempts(ok) | DPS best / mean±std | acc% best / mean±std | hits/shots | off |
|---|---|---|---|---|---|
| static | 3m_a | 2 | 88.42 / 88.41±0.00 | 100.00 / 100.00±0.00 | 356/356 | 0 |
| static | 3m_b | 2 | 89.41 / 89.20±0.21 | 100.00 / 100.00±0.00 | 359/359 | 0 |
| translation | 3m_a | 2 | 76.50 / 75.50±1.00 | 92.77 / 92.12±0.65 | 304/330 | 0 |
| translation | 3m_b | 2 | 77.97 / 77.01±0.96 | 93.29 / 93.10±0.20 | 310/333 | 0 |
| rotation | 3m_a | 2 | 18.38 / 17.39±0.98 | 48.05 / 45.18±2.87 | 70/155 | 0 |
| rotation | 3m_b | 2 | 18.87 / 18.38±0.50 | 45.24 / 44.31±0.93 | 74/167 | 0 |

## 3. 场景跨 session 重复性（每 session 取该场景 best attempt）

| 场景 | session 数 | DPS: 各 session best | DPS 跨 session mean±std | acc%: 各 session best | acc 跨 session mean±std |
|---|---|---|---|---|---|
| static | 2 | 88.42/89.41 | 88.91±0.50 | 100.00/100.00 | 100.00±0.00 |
| translation | 2 | 76.50/77.97 | 77.24±0.74 | 92.77/93.29 | 93.03±0.26 |
| rotation | 2 | 18.38/18.87 | 18.63±0.25 | 48.05/45.24 | 46.65±1.41 |

## 4. 相位/诊断与开火门控（每 session 取该场景最好 attempt 的诊断摘要）

| session | 场景 | diagnostic top3 | TEMP_LOST% | can_control% | can_fire% | denied | settled 子原因 top2 |
|---|---|---|---|---|---|---|---|
| 3m_a | static | PnP + statistical mesh observable fit; mounting assumed:976 | - | 100.0 | 100.0 | - | - |
| 3m_a | static | PnP + statistical mesh observable fit; mounting assumed:981 | - | 100.0 | 100.0 | - | - |
| 3m_a | translation | PnP + statistical mesh observable fit; mounting assumed:965 | - | 100.0 | 77.8 | unsettled:253 | command_yaw_jump:128, unexplained:77 |
| 3m_a | translation | PnP + statistical mesh observable fit; mounting assumed:1019 | - | 100.0 | 73.5 | unsettled:315 | measured_yaw_lag:222, command_yaw_jump:157 |
| 3m_a | rotation | PnP + statistical mesh observable fit; mounting assumed:604, no associated detection:450, position/velocity innovation rejected:25 | 43.5 | 50.9 | 26.6 | unsettled:242, no_previous_command:44 | measured_yaw_lag:227, command_yaw_jump:113 |
| 3m_a | rotation | PnP + statistical mesh observable fit; mounting assumed:650, no associated detection:449, position/velocity innovation rejected:19 | 41.4 | 52.0 | 24.4 | no_previous_command:43, unsettled:290 | measured_yaw_lag:251, unexplained:19 |
| 3m_b | static | PnP + statistical mesh observable fit; mounting assumed:957 | - | 100.0 | 100.0 | - | - |
| 3m_b | static | PnP + statistical mesh observable fit; mounting assumed:902 | - | 99.9 | 99.8 | no_previous_command:1 | - |
| 3m_b | translation | PnP + statistical mesh observable fit; mounting assumed:1016 | - | 100.0 | 76.1 | unsettled:281 | command_yaw_jump:142, unexplained:36 |
| 3m_b | translation | PnP + statistical mesh observable fit; mounting assumed:980 | - | 100.0 | 76.0 | unsettled:278 | command_yaw_jump:141, unexplained:76 |
| 3m_b | rotation | PnP + statistical mesh observable fit; mounting assumed:599, no associated detection:434, position/velocity innovation rejected:22 | 43.0 | 52.3 | 28.6 | no_previous_command:40, unsettled:235 | measured_yaw_lag:215, command_yaw_jump:107 |
| 3m_b | rotation | PnP + statistical mesh observable fit; mounting assumed:627, no associated detection:427, position/velocity innovation rejected:27 | 41.6 | 52.4 | 27.3 | no_previous_command:47, unsettled:251 | measured_yaw_lag:213, command_yaw_jump:116 |

## 5. 弹道分类与可转化命中上界

| session | 场景 | # | Armor | Body | Env | QF | Expired | 弹着偏移 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 归零上界命中 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 3m_a | static | 1 | 178 | 0 | 0 | 0 | 0 | 6.2 | 0/0/0 | 0 | 178 |
| 3m_a | static | 2 | 179 | 0 | 0 | 0 | 0 | 6.2 | 0/0/0 | 0 | 179 |
| 3m_a | translation | 1 | 154 | 12 | 0 | 0 | 0 | 6.0 | 12/0/0 | 0 | 163 |
| 3m_a | translation | 2 | 150 | 14 | 0 | 0 | 0 | 6.1 | 12/2/0 | 0 | 161 |
| 3m_a | rotation | 1 | 33 | 3 | 1 | 41 | 0 | 6.0 | 28/16/1 | 18 | 52 |
| 3m_a | rotation | 2 | 38 | 7 | 1 | 32 | 0 | 5.9 | 33/6/1 | 29 | 70 |
| 3m_b | static | 1 | 180 | 0 | 0 | 0 | 0 | 6.1 | 0/0/0 | 0 | 180 |
| 3m_b | static | 2 | 179 | 0 | 0 | 0 | 0 | 6.2 | 0/0/0 | 0 | 179 |
| 3m_b | translation | 1 | 158 | 12 | 0 | 0 | 0 | 6.1 | 12/0/0 | 0 | 164 |
| 3m_b | translation | 2 | 154 | 11 | 0 | 0 | 0 | 6.1 | 8/3/0 | 0 | 160 |
| 3m_b | rotation | 1 | 36 | 7 | 0 | 40 | 0 | 6.1 | 35/12/0 | 27 | 66 |
| 3m_b | rotation | 2 | 39 | 8 | 0 | 38 | 0 | 5.9 | 34/8/4 | 22 | 61 |

---

生成：python3 experiments/analyze_run.py <run> 逐 run；python3 experiments/baseline_table.py <baseline 目录> 汇总。
