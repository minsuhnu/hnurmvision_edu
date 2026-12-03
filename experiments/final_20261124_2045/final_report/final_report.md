# 最终验收证据报告

全部为 Daedalus 仿真闭环、计分面板口径；GT 仅用于离线评估；QF 相关为推断并单独标注。

## 1. 条件清单

| 条件 | 目录 | 距离 m | 后端 | 场景 | sim 覆盖 | 构建/tracking sha256 | 告警 |
|---|---|---|---|---|---|---|---|
| 3m_a | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a | 3.0 | opencv | static, translation, rotation | {} | {"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462", "simulation.yaml": "b49220453720"} | - |
| 3m_b | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b | 3.0 | opencv | static, translation, rotation | {} | {"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462", "simulation.yaml": "b49220453720"} | - |
| far45 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45 | 4.5 | opencv | static | {"training.targets_x": "-6.5"} | {"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462", "simulation.yaml": "b49220453720"} | no Armor impacts on a moving target; simulator-clock offset kept at the coarse estimate - per-shot GT distance analysis is unreliable, terminal-impact kinds remain valid |
| far6 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6 | 6.0 | opencv | static | {"training.targets_x": "-5.0"} | {"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462", "simulation.yaml": "b49220453720"} | no Armor impacts on a moving target; simulator-clock offset kept at the coarse estimate - per-shot GT distance analysis is unreliable, terminal-impact kinds remain valid |
| hyb3m | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m | 3.0 | hybrid | static, translation, rotation | {} | {"training": "818f0cc71b21", "lesson05_tracking.yaml": "dbf28a283462", "simulation.yaml": "b49220453720"} | - |

## 2. 汇总（条件 × 场景）

| 条件 | 场景 | attempts(ok) | DPS best/mean | 上界DPS best/mean | acc% best/mean | 含QF命中率 mean | control% mean | can_fire% mean | launch/s mean | reacq | hits/shots | off |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3m_a | static | 2/2 | 89.90 / 89.40 | 89.90 / 89.40 | 100.00 / 100.00 | 100.0 | 100.0 | 99.5 | 8.9 | 0 | 360/360 | 0 |
| 3m_a | translation | 2/2 | 79.97 / 78.97 | 80.47 / 79.47 | 96.41 / 95.78 | 95.8 | 97.8 | 75.6 | 8.2 | 6 | 318/332 | 0 |
| 3m_a | rotation | 2/2 | 18.89 / 17.89 | 30.32 / 29.57 | 33.93 / 31.75 | 52.4 | 79.7 | 32.8 | 5.7 | 247 | 72/227 | 0 |
| 3m_b | static | 2/2 | 89.89 / 89.65 | 89.89 / 89.65 | 100.00 / 100.00 | 100.0 | 100.0 | 99.9 | 9.0 | 0 | 361/361 | 0 |
| 3m_b | translation | 2/2 | 76.55 / 73.29 | 77.05 / 73.79 | 94.48 / 91.86 | 91.9 | 97.0 | 68.7 | 8.0 | 12 | 295/321 | 0 |
| 3m_b | rotation | 2/2 | 25.33 / 23.84 | 39.23 / 38.98 | 39.84 / 38.67 | 63.4 | 78.0 | 38.8 | 6.1 | 267 | 96/248 | 0 |
| far45 | static | 2/2 | 88.49 / 87.20 | 88.49 / 87.20 | 100.00 / 98.60 | 98.6 | 99.9 | 97.2 | 8.8 | 0 | 351/356 | 0 |
| far6 | static | 1/2 | 67.95 / 67.95 | 67.95 / 67.95 | 97.92 / 97.92 | 97.9 | 75.3 | 60.4 | 6.7 | 10 | 141/144 | 0 |
| hyb3m | static | 2/2 | 89.98 / 89.20 | 89.98 / 89.20 | 100.00 / 100.00 | 100.0 | 100.0 | 99.6 | 8.9 | 0 | 359/359 | 0 |
| hyb3m | translation | 2/2 | 83.51 / 82.98 | 83.51 / 82.98 | 98.25 / 98.24 | 98.2 | 99.2 | 80.1 | 8.4 | 1 | 334/340 | 0 |
| hyb3m | rotation | 2/2 | 29.30 / 27.81 | 45.19 / 44.20 | 46.46 / 43.93 | 69.8 | 81.2 | 42.5 | 6.4 | 209 | 112/255 | 0 |

## 3. 每 attempt 明细

| 条件 | 场景 | # | 状态 | shots | hits | acc% | DPS | 上界DPS | off | test_s | launch/s | control% | TRACK% | can_fire% | proc p50/p95 | age p50/p95 | 面板截图 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 3m_a | static | 1 | ok | 181 | 181 | 100.00 | 89.90 | 89.9 | 0 | 20.1 | 9.0 | 100.0 | 100.0 | 99.1 | 18.7/19.8 | 60.2/67.7 | static_1_panel.png |
| 3m_a | static | 2 | ok | 179 | 179 | 100.00 | 88.91 | 88.9 | 0 | 20.1 | 8.8 | 100.0 | 100.0 | 100.0 | 18.7/20.2 | 59.8/68.0 | static_2_panel.png |
| 3m_a | translation | 1 | ok | 165 | 157 | 95.15 | 77.98 | 78.5 | 0 | 20.1 | 8.2 | 97.7 | 97.9 | 74.6 | 18.7/20.6 | 60.1/68.3 | translation_1_panel.png |
| 3m_a | translation | 2 | ok | 167 | 161 | 96.41 | 79.97 | 80.5 | 0 | 20.1 | 8.3 | 97.9 | 97.9 | 76.6 | 18.3/19.2 | 59.1/65.4 | translation_2_panel.png |
| 3m_a | rotation | 1 | ok | 112 | 38 | 33.93 | 18.89 | 30.3 | 0 | 20.1 | 5.6 | 79.9 | 87.1 | 32.0 | 18.0/19.0 | 58.3/64.6 | rotation_1_panel.png |
| 3m_a | rotation | 2 | ok | 115 | 34 | 29.57 | 16.90 | 28.8 | 0 | 20.1 | 5.7 | 79.5 | 86.4 | 33.7 | 17.9/19.1 | 59.4/66.2 | rotation_2_panel.png |
| 3m_b | static | 1 | ok | 181 | 181 | 100.00 | 89.89 | 89.9 | 0 | 20.1 | 9.0 | 100.0 | 100.0 | 99.8 | 20.4/30.6 | 65.7/79.3 | static_1_panel.png |
| 3m_b | static | 2 | ok | 180 | 180 | 100.00 | 89.41 | 89.4 | 0 | 20.1 | 8.9 | 100.0 | 100.0 | 100.0 | 18.8/20.6 | 60.7/70.3 | static_2_panel.png |
| 3m_b | translation | 1 | ok | 158 | 141 | 89.24 | 70.03 | 70.5 | 0 | 20.1 | 7.8 | 96.8 | 97.3 | 64.6 | 18.2/19.2 | 58.6/65.6 | translation_1_panel.png |
| 3m_b | translation | 2 | ok | 163 | 154 | 94.48 | 76.55 | 77.0 | 0 | 20.1 | 8.2 | 97.2 | 97.4 | 72.8 | 18.4/19.3 | 59.4/66.1 | translation_2_panel.png |
| 3m_b | rotation | 1 | ok | 128 | 51 | 39.84 | 25.33 | 38.7 | 0 | 20.1 | 6.3 | 78.4 | 86.2 | 41.3 | 18.0/19.2 | 58.6/65.2 | rotation_1_panel.png |
| 3m_b | rotation | 2 | ok | 120 | 45 | 37.50 | 22.34 | 39.2 | 0 | 20.1 | 5.9 | 77.5 | 85.3 | 36.2 | 18.1/19.2 | 58.3/64.3 | rotation_2_panel.png |
| far45 | static | 1 | ok | 178 | 173 | 97.19 | 85.91 | 85.9 | 0 | 20.1 | 8.8 | 99.7 | 99.7 | 94.5 | 18.1/19.2 | 58.2/64.4 | static_1_panel.png |
| far45 | static | 2 | ok | 178 | 178 | 100.00 | 88.49 | 88.5 | 0 | 20.1 | 8.8 | 100.0 | 100.0 | 100.0 | 18.0/18.8 | 58.3/64.4 | static_2_panel.png |
| far6 | static | 1 | ok | 144 | 141 | 97.92 | 67.95 | 68.0 | 0 | 20.7 | 6.7 | 75.3 | 76.1 | 60.4 | 18.4/21.1 | 56.9/66.8 | static_1_panel.png |
| far6 | static | 2 | invalid_score_window | 216 | 214 | 99.07 | 89.36 | 89.4 | 0 | 23.9 | 7.6 | 100.0 | 100.0 | 100.0 | 16.8/18.3 | 55.7/61.8 | static_2_r1_panel.png |
| hyb3m | static | 1 | ok | 178 | 178 | 100.00 | 88.41 | 88.4 | 0 | 20.1 | 8.8 | 100.0 | 100.0 | 99.3 | 19.6/23.2 | 62.5/74.9 | static_1_r1_panel.png |
| hyb3m | static | 2 | ok | 181 | 181 | 100.00 | 89.98 | 90.0 | 0 | 20.1 | 8.9 | 100.0 | 100.0 | 100.0 | 18.7/21.3 | 59.4/70.1 | static_2_panel.png |
| hyb3m | translation | 1 | ok | 171 | 168 | 98.25 | 83.51 | 83.5 | 0 | 20.1 | 8.5 | 99.5 | 99.6 | 80.7 | 17.3/25.2 | 56.6/73.3 | translation_1_panel.png |
| hyb3m | translation | 2 | ok | 169 | 166 | 98.22 | 82.44 | 82.4 | 0 | 20.1 | 8.3 | 99.0 | 99.0 | 79.4 | 18.8/30.3 | 60.4/80.0 | translation_2_panel.png |
| hyb3m | rotation | 1 | ok | 127 | 59 | 46.46 | 29.30 | 43.2 | 0 | 20.1 | 6.3 | 81.1 | 86.4 | 41.7 | 19.3/29.8 | 64.3/82.4 | rotation_1_panel.png |
| hyb3m | rotation | 2 | ok | 128 | 53 | 41.41 | 26.32 | 45.2 | 0 | 20.1 | 6.4 | 81.2 | 86.3 | 43.3 | 19.3/29.3 | 63.8/79.9 | rotation_2_panel.png |

## 4. 弹道分类

| 条件 | 场景 | # | Armor | Body | Env | QF | Expired | QF可转化 | 近失<4/擦边4-8/远失>8 |
|---|---|---|---|---|---|---|---|---|---|
| 3m_a | static | 1 | 182 | 0 | 0 | 0 | 0 | 0 | 0/0/0 |
| 3m_a | static | 2 | 178 | 0 | 0 | 0 | 0 | 0 | 0/0/0 |
| 3m_a | translation | 1 | 157 | 8 | 0 | 0 | 0 | 0 | 1/4/3 |
| 3m_a | translation | 2 | 161 | 6 | 0 | 0 | 0 | 0 | 0/6/0 |
| 3m_a | rotation | 1 | 38 | 15 | 4 | 56 | 0 | 23 | 22/23/30 |
| 3m_a | rotation | 2 | 34 | 19 | 8 | 54 | 0 | 24 | 26/29/26 |
| 3m_b | static | 1 | 181 | 0 | 0 | 0 | 0 | 0 | 0/0/0 |
| 3m_b | static | 2 | 180 | 0 | 0 | 0 | 0 | 0 | 0/0/0 |
| 3m_b | translation | 1 | 141 | 16 | 1 | 0 | 0 | 0 | 1/6/10 |
| 3m_b | translation | 2 | 155 | 9 | 0 | 0 | 0 | 0 | 1/6/2 |
| 3m_b | rotation | 1 | 51 | 20 | 5 | 51 | 0 | 27 | 27/21/28 |
| 3m_b | rotation | 2 | 44 | 21 | 3 | 51 | 0 | 34 | 30/26/19 |
| far45 | static | 1 | 173 | 5 | 0 | 0 | 0 | 0 | 1/3/1 |
| far45 | static | 2 | 178 | 0 | 0 | 0 | 0 | 0 | 0/0/0 |
| far6 | static | 1 | 137 | 1 | 1 | 0 | 0 | 0 | 0/0/2 |
| far6 | static | 2 | 182 | 0 | 0 | 0 | 0 | 0 | 0/0/0 |
| hyb3m | static | 1 | 178 | 0 | 0 | 0 | 0 | 0 | 0/0/0 |
| hyb3m | static | 2 | 180 | 0 | 0 | 0 | 0 | 0 | 0/0/0 |
| hyb3m | translation | 1 | 168 | 3 | 0 | 0 | 0 | 0 | 0/3/0 |
| hyb3m | translation | 2 | 165 | 3 | 0 | 0 | 0 | 0 | 0/3/0 |
| hyb3m | rotation | 1 | 59 | 14 | 6 | 48 | 0 | 28 | 28/17/23 |
| hyb3m | rotation | 2 | 53 | 12 | 8 | 56 | 0 | 38 | 30/27/19 |

## 5. 验收检查

| 条件 | 检查 | 结果 |
|---|---|---|
| 3m_a | analyze warnings | 无 |
| 3m_a | static_1 off_target==0 | 通过 |
| 3m_a | static_1 test_seconds≈设定值 | 通过 |
| 3m_a | static_1 status | ok |
| 3m_a | static_2 off_target==0 | 通过 |
| 3m_a | static_2 test_seconds≈设定值 | 通过 |
| 3m_a | static_2 status | ok |
| 3m_a | translation_1 off_target==0 | 通过 |
| 3m_a | translation_1 test_seconds≈设定值 | 通过 |
| 3m_a | translation_1 status | ok |
| 3m_a | translation_2 off_target==0 | 通过 |
| 3m_a | translation_2 test_seconds≈设定值 | 通过 |
| 3m_a | translation_2 status | ok |
| 3m_a | rotation_1 off_target==0 | 通过 |
| 3m_a | rotation_1 test_seconds≈设定值 | 通过 |
| 3m_a | rotation_1 status | ok |
| 3m_a | rotation_2 off_target==0 | 通过 |
| 3m_a | rotation_2 test_seconds≈设定值 | 通过 |
| 3m_a | rotation_2 status | ok |
| 3m_b | analyze warnings | 无 |
| 3m_b | static_1 off_target==0 | 通过 |
| 3m_b | static_1 test_seconds≈设定值 | 通过 |
| 3m_b | static_1 status | ok |
| 3m_b | static_2 off_target==0 | 通过 |
| 3m_b | static_2 test_seconds≈设定值 | 通过 |
| 3m_b | static_2 status | ok |
| 3m_b | translation_1 off_target==0 | 通过 |
| 3m_b | translation_1 test_seconds≈设定值 | 通过 |
| 3m_b | translation_1 status | ok |
| 3m_b | translation_2 off_target==0 | 通过 |
| 3m_b | translation_2 test_seconds≈设定值 | 通过 |
| 3m_b | translation_2 status | ok |
| 3m_b | rotation_1 off_target==0 | 通过 |
| 3m_b | rotation_1 test_seconds≈设定值 | 通过 |
| 3m_b | rotation_1 status | ok |
| 3m_b | rotation_2 off_target==0 | 通过 |
| 3m_b | rotation_2 test_seconds≈设定值 | 通过 |
| 3m_b | rotation_2 status | ok |
| far45 | analyze warnings | no Armor impacts on a moving target; simulator-clock offset kept at the coarse estimate - per-shot GT distance analysis is unreliable, terminal-impact kinds remain valid |
| far45 | static_1 off_target==0 | 通过 |
| far45 | static_1 test_seconds≈设定值 | 通过 |
| far45 | static_1 status | ok |
| far45 | static_2 off_target==0 | 通过 |
| far45 | static_2 test_seconds≈设定值 | 通过 |
| far45 | static_2 status | ok |
| far6 | analyze warnings | no Armor impacts on a moving target; simulator-clock offset kept at the coarse estimate - per-shot GT distance analysis is unreliable, terminal-impact kinds remain valid |
| far6 | static_1 off_target==0 | 通过 |
| far6 | static_1 test_seconds≈设定值 | 通过 |
| far6 | static_1 status | ok |
| far6 | static_2 off_target==0 | 通过 |
| far6 | static_2 test_seconds≈设定值 | 通过 |
| far6 | static_2 status | invalid_score_window |
| hyb3m | analyze warnings | 无 |
| hyb3m | static_1 off_target==0 | 通过 |
| hyb3m | static_1 test_seconds≈设定值 | 通过 |
| hyb3m | static_1 status | ok |
| hyb3m | static_2 off_target==0 | 通过 |
| hyb3m | static_2 test_seconds≈设定值 | 通过 |
| hyb3m | static_2 status | ok |
| hyb3m | translation_1 off_target==0 | 通过 |
| hyb3m | translation_1 test_seconds≈设定值 | 通过 |
| hyb3m | translation_1 status | ok |
| hyb3m | translation_2 off_target==0 | 通过 |
| hyb3m | translation_2 test_seconds≈设定值 | 通过 |
| hyb3m | translation_2 status | ok |
| hyb3m | rotation_1 off_target==0 | 通过 |
| hyb3m | rotation_1 test_seconds≈设定值 | 通过 |
| hyb3m | rotation_1 status | ok |
| hyb3m | rotation_2 off_target==0 | 通过 |
| hyb3m | rotation_2 test_seconds≈设定值 | 通过 |
| hyb3m | rotation_2 status | ok |

## 6. 证据文件

- 3m_a：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/static_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/static_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/static_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/static_2_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/translation_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/translation_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/translation_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/translation_2_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/rotation_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/rotation_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/rotation_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/rotation_2_scores.json
- 3m_b：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/static_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/static_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/static_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/static_2_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/translation_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/translation_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/translation_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/translation_2_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/rotation_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/rotation_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/rotation_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/rotation_2_scores.json
- far45：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/static_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/static_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/static_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/static_2_scores.json
- far6：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/static_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/static_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/static_2_r1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/static_2_r1_scores.json
- hyb3m：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/static_1_r1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/static_1_r1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/static_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/static_2_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/translation_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/translation_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/translation_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/translation_2_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/rotation_1_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/rotation_1_scores.json
  - 面板截图：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/rotation_2_panel.png
  - 计分导出：/home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/rotation_2_scores.json

---

生成：python3 experiments/final_report.py --out <dir> label=run_dir ...；单 run 指标由 experiments/analyze_run.py 产出。
