# 最终验收检查

检查项：278，通过：275，失败：3。

## 失败项

| run | 检查 | 详情 |
|---|---|---|
| far6 | run_summary ok | attempts=1/2 |
| far6 | attempt static_2_r1 status | invalid_score_window |
| far6 | attempt static_2_r1 test_seconds | 23.95 |

## 全部检查

| run | 检查 | 结果 | 详情 |
|---|---|---|---|
| frozen | sha training | 通过 | 818f0cc71b21b02d vs 818f0cc71b21b02d |
| frozen | sha configs/lesson04_lamp_meshes.json | 通过 | c1d4bc5dab3b1a5e vs c1d4bc5dab3b1a5e |
| frozen | sha configs/lesson05_tracking.yaml | 通过 | dbf28a283462adbd vs dbf28a283462adbd |
| frozen | sha configs/simulation.yaml | 通过 | b492204537201357 vs b492204537201357 |
| frozen | sha source/source_snapshot.tar | 通过 | 82c6a652c64cd1e5 vs 82c6a652c64cd1e5 |
| 3m_a | frozen sha training | 通过 | run中=818f0cc71b21 frozen=818f0cc71b21 |
| 3m_a | frozen sha lesson04_lamp_meshes.json | 通过 | run provenance 未记录该输入（frozen 文件本身在校验中查） |
| 3m_a | frozen sha lesson05_tracking.yaml | 通过 | run中=dbf28a283462 frozen=dbf28a283462 |
| 3m_a | frozen sha simulation.yaml | 通过 | run中=b49220453720 frozen=b49220453720 |
| 3m_a | binary 来自冻结目录 | 通过 | /home/minsu/RM/frozen/final_20261124_2045/training |
| 3m_a | run_summary ok | 通过 | attempts=6/6 |
| 3m_a | 无 training 重启 | 通过 | [] |
| 3m_a | run 未中止 | 通过 | None |
| 3m_a | 日志存在 aim.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/aim.jsonl |
| 3m_a | 日志存在 detections.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/detections.jsonl |
| 3m_a | 日志存在 io.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/io.jsonl |
| 3m_a | 日志存在 timing.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/timing.jsonl |
| 3m_a | 日志存在 gt.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/gt.jsonl |
| 3m_a | 日志存在 hits.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/hits.jsonl |
| 3m_a | 日志存在 run_summary.json | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/run_summary.json |
| 3m_a | attempt static_1 status | 通过 | ok |
| 3m_a | attempt static_1 off_target==0 | 通过 | 0 |
| 3m_a | attempt static_1 test_seconds | 通过 | 20.13 |
| 3m_a | attempt static_1 3m 静止命中率=100% | 通过 | acc=100.00% |
| 3m_a | attempt static_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/static_1_panel.png |
| 3m_a | attempt static_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/static_1_scores.json |
| 3m_a | attempt static_2 status | 通过 | ok |
| 3m_a | attempt static_2 off_target==0 | 通过 | 0 |
| 3m_a | attempt static_2 test_seconds | 通过 | 20.13 |
| 3m_a | attempt static_2 3m 静止命中率=100% | 通过 | acc=100.00% |
| 3m_a | attempt static_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/static_2_panel.png |
| 3m_a | attempt static_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/static_2_scores.json |
| 3m_a | attempt translation_1 status | 通过 | ok |
| 3m_a | attempt translation_1 off_target==0 | 通过 | 0 |
| 3m_a | attempt translation_1 test_seconds | 通过 | 20.13 |
| 3m_a | attempt translation_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/translation_1_panel.png |
| 3m_a | attempt translation_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/translation_1_scores.json |
| 3m_a | attempt translation_2 status | 通过 | ok |
| 3m_a | attempt translation_2 off_target==0 | 通过 | 0 |
| 3m_a | attempt translation_2 test_seconds | 通过 | 20.13 |
| 3m_a | attempt translation_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/translation_2_panel.png |
| 3m_a | attempt translation_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/translation_2_scores.json |
| 3m_a | attempt rotation_1 status | 通过 | ok |
| 3m_a | attempt rotation_1 off_target==0 | 通过 | 0 |
| 3m_a | attempt rotation_1 test_seconds | 通过 | 20.12 |
| 3m_a | attempt rotation_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/rotation_1_panel.png |
| 3m_a | attempt rotation_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/rotation_1_scores.json |
| 3m_a | attempt rotation_2 status | 通过 | ok |
| 3m_a | attempt rotation_2 off_target==0 | 通过 | 0 |
| 3m_a | attempt rotation_2 test_seconds | 通过 | 20.12 |
| 3m_a | attempt rotation_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/rotation_2_panel.png |
| 3m_a | attempt rotation_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_a/rotation_2_scores.json |
| 3m_a | frozen-output 门禁 | 通过 | 命中 0 个 attempt |
| 3m_b | frozen sha training | 通过 | run中=818f0cc71b21 frozen=818f0cc71b21 |
| 3m_b | frozen sha lesson04_lamp_meshes.json | 通过 | run provenance 未记录该输入（frozen 文件本身在校验中查） |
| 3m_b | frozen sha lesson05_tracking.yaml | 通过 | run中=dbf28a283462 frozen=dbf28a283462 |
| 3m_b | frozen sha simulation.yaml | 通过 | run中=b49220453720 frozen=b49220453720 |
| 3m_b | binary 来自冻结目录 | 通过 | /home/minsu/RM/frozen/final_20261124_2045/training |
| 3m_b | run_summary ok | 通过 | attempts=6/6 |
| 3m_b | 无 training 重启 | 通过 | [] |
| 3m_b | run 未中止 | 通过 | None |
| 3m_b | 日志存在 aim.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/aim.jsonl |
| 3m_b | 日志存在 detections.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/detections.jsonl |
| 3m_b | 日志存在 io.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/io.jsonl |
| 3m_b | 日志存在 timing.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/timing.jsonl |
| 3m_b | 日志存在 gt.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/gt.jsonl |
| 3m_b | 日志存在 hits.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/hits.jsonl |
| 3m_b | 日志存在 run_summary.json | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/run_summary.json |
| 3m_b | attempt static_1 status | 通过 | ok |
| 3m_b | attempt static_1 off_target==0 | 通过 | 0 |
| 3m_b | attempt static_1 test_seconds | 通过 | 20.14 |
| 3m_b | attempt static_1 3m 静止命中率=100% | 通过 | acc=100.00% |
| 3m_b | attempt static_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/static_1_panel.png |
| 3m_b | attempt static_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/static_1_scores.json |
| 3m_b | attempt static_2 status | 通过 | ok |
| 3m_b | attempt static_2 off_target==0 | 通过 | 0 |
| 3m_b | attempt static_2 test_seconds | 通过 | 20.13 |
| 3m_b | attempt static_2 3m 静止命中率=100% | 通过 | acc=100.00% |
| 3m_b | attempt static_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/static_2_panel.png |
| 3m_b | attempt static_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/static_2_scores.json |
| 3m_b | attempt translation_1 status | 通过 | ok |
| 3m_b | attempt translation_1 off_target==0 | 通过 | 0 |
| 3m_b | attempt translation_1 test_seconds | 通过 | 20.13 |
| 3m_b | attempt translation_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/translation_1_panel.png |
| 3m_b | attempt translation_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/translation_1_scores.json |
| 3m_b | attempt translation_2 status | 通过 | ok |
| 3m_b | attempt translation_2 off_target==0 | 通过 | 0 |
| 3m_b | attempt translation_2 test_seconds | 通过 | 20.12 |
| 3m_b | attempt translation_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/translation_2_panel.png |
| 3m_b | attempt translation_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/translation_2_scores.json |
| 3m_b | attempt rotation_1 status | 通过 | ok |
| 3m_b | attempt rotation_1 off_target==0 | 通过 | 0 |
| 3m_b | attempt rotation_1 test_seconds | 通过 | 20.13 |
| 3m_b | attempt rotation_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/rotation_1_panel.png |
| 3m_b | attempt rotation_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/rotation_1_scores.json |
| 3m_b | attempt rotation_2 status | 通过 | ok |
| 3m_b | attempt rotation_2 off_target==0 | 通过 | 0 |
| 3m_b | attempt rotation_2 test_seconds | 通过 | 20.14 |
| 3m_b | attempt rotation_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/rotation_2_panel.png |
| 3m_b | attempt rotation_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/3m_b/rotation_2_scores.json |
| 3m_b | frozen-output 门禁 | 通过 | 命中 0 个 attempt |
| far45 | frozen sha training | 通过 | run中=818f0cc71b21 frozen=818f0cc71b21 |
| far45 | frozen sha lesson04_lamp_meshes.json | 通过 | run provenance 未记录该输入（frozen 文件本身在校验中查） |
| far45 | frozen sha lesson05_tracking.yaml | 通过 | run中=dbf28a283462 frozen=dbf28a283462 |
| far45 | frozen sha simulation.yaml | 通过 | run中=b49220453720 frozen=b49220453720 |
| far45 | binary 来自冻结目录 | 通过 | /home/minsu/RM/frozen/final_20261124_2045/training |
| far45 | run_summary ok | 通过 | attempts=2/2 |
| far45 | 无 training 重启 | 通过 | [] |
| far45 | run 未中止 | 通过 | None |
| far45 | 日志存在 aim.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/aim.jsonl |
| far45 | 日志存在 detections.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/detections.jsonl |
| far45 | 日志存在 io.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/io.jsonl |
| far45 | 日志存在 timing.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/timing.jsonl |
| far45 | 日志存在 gt.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/gt.jsonl |
| far45 | 日志存在 hits.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/hits.jsonl |
| far45 | 日志存在 run_summary.json | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/run_summary.json |
| far45 | attempt static_1 status | 通过 | ok |
| far45 | attempt static_1 off_target==0 | 通过 | 0 |
| far45 | attempt static_1 test_seconds | 通过 | 20.14 |
| far45 | attempt static_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/static_1_panel.png |
| far45 | attempt static_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/static_1_scores.json |
| far45 | attempt static_2 status | 通过 | ok |
| far45 | attempt static_2 off_target==0 | 通过 | 0 |
| far45 | attempt static_2 test_seconds | 通过 | 20.12 |
| far45 | attempt static_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/static_2_panel.png |
| far45 | attempt static_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far45/static_2_scores.json |
| far45 | frozen-output 门禁 | 通过 | 命中 0 个 attempt |
| far6 | frozen sha training | 通过 | run中=818f0cc71b21 frozen=818f0cc71b21 |
| far6 | frozen sha lesson04_lamp_meshes.json | 通过 | run provenance 未记录该输入（frozen 文件本身在校验中查） |
| far6 | frozen sha lesson05_tracking.yaml | 通过 | run中=dbf28a283462 frozen=dbf28a283462 |
| far6 | frozen sha simulation.yaml | 通过 | run中=b49220453720 frozen=b49220453720 |
| far6 | binary 来自冻结目录 | 通过 | /home/minsu/RM/frozen/final_20261124_2045/training |
| far6 | run_summary ok | 失败 | attempts=1/2 |
| far6 | 无 training 重启 | 通过 | [] |
| far6 | run 未中止 | 通过 | None |
| far6 | 日志存在 aim.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/aim.jsonl |
| far6 | 日志存在 detections.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/detections.jsonl |
| far6 | 日志存在 io.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/io.jsonl |
| far6 | 日志存在 timing.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/timing.jsonl |
| far6 | 日志存在 gt.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/gt.jsonl |
| far6 | 日志存在 hits.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/hits.jsonl |
| far6 | 日志存在 run_summary.json | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/run_summary.json |
| far6 | attempt static_1 status | 通过 | ok |
| far6 | attempt static_1 off_target==0 | 通过 | 0 |
| far6 | attempt static_1 test_seconds | 通过 | 20.75 |
| far6 | attempt static_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/static_1_panel.png |
| far6 | attempt static_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/static_1_scores.json |
| far6 | attempt static_2_r1 status | 失败 | invalid_score_window |
| far6 | attempt static_2_r1 off_target==0 | 通过 | 0 |
| far6 | attempt static_2_r1 test_seconds | 失败 | 23.95 |
| far6 | attempt static_2_r1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/static_2_r1_panel.png |
| far6 | attempt static_2_r1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6/static_2_r1_scores.json |
| far6 | frozen-output 门禁 | 通过 | 命中 0 个 attempt |
| far6b | frozen sha training | 通过 | run中=818f0cc71b21 frozen=818f0cc71b21 |
| far6b | frozen sha lesson04_lamp_meshes.json | 通过 | run provenance 未记录该输入（frozen 文件本身在校验中查） |
| far6b | frozen sha lesson05_tracking.yaml | 通过 | run中=dbf28a283462 frozen=dbf28a283462 |
| far6b | frozen sha simulation.yaml | 通过 | run中=b49220453720 frozen=b49220453720 |
| far6b | binary 来自冻结目录 | 通过 | /home/minsu/RM/frozen/final_20261124_2045/training |
| far6b | run_summary ok | 通过 | attempts=2/2 |
| far6b | 无 training 重启 | 通过 | [] |
| far6b | run 未中止 | 通过 | None |
| far6b | 日志存在 aim.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/aim.jsonl |
| far6b | 日志存在 detections.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/detections.jsonl |
| far6b | 日志存在 io.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/io.jsonl |
| far6b | 日志存在 timing.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/timing.jsonl |
| far6b | 日志存在 gt.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/gt.jsonl |
| far6b | 日志存在 hits.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/hits.jsonl |
| far6b | 日志存在 run_summary.json | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/run_summary.json |
| far6b | attempt static_1 status | 通过 | ok |
| far6b | attempt static_1 off_target==0 | 通过 | 0 |
| far6b | attempt static_1 test_seconds | 通过 | 20.13 |
| far6b | attempt static_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/static_1_panel.png |
| far6b | attempt static_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/static_1_scores.json |
| far6b | attempt static_2 status | 通过 | ok |
| far6b | attempt static_2 off_target==0 | 通过 | 0 |
| far6b | attempt static_2 test_seconds | 通过 | 20.14 |
| far6b | attempt static_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/static_2_panel.png |
| far6b | attempt static_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/far6b/static_2_scores.json |
| far6b | frozen-output 门禁 | 通过 | 命中 0 个 attempt |
| hyb3m | frozen sha training | 通过 | run中=818f0cc71b21 frozen=818f0cc71b21 |
| hyb3m | frozen sha lesson04_lamp_meshes.json | 通过 | run provenance 未记录该输入（frozen 文件本身在校验中查） |
| hyb3m | frozen sha lesson05_tracking.yaml | 通过 | run中=dbf28a283462 frozen=dbf28a283462 |
| hyb3m | frozen sha simulation.yaml | 通过 | run中=b49220453720 frozen=b49220453720 |
| hyb3m | binary 来自冻结目录 | 通过 | /home/minsu/RM/frozen/final_20261124_2045/training |
| hyb3m | run_summary ok | 通过 | attempts=6/6 |
| hyb3m | 无 training 重启 | 通过 | [] |
| hyb3m | run 未中止 | 通过 | None |
| hyb3m | 日志存在 aim.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/aim.jsonl |
| hyb3m | 日志存在 detections.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/detections.jsonl |
| hyb3m | 日志存在 io.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/io.jsonl |
| hyb3m | 日志存在 timing.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/timing.jsonl |
| hyb3m | 日志存在 gt.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/gt.jsonl |
| hyb3m | 日志存在 hits.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/hits.jsonl |
| hyb3m | 日志存在 run_summary.json | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/run_summary.json |
| hyb3m | attempt static_1_r1 status | 通过 | ok |
| hyb3m | attempt static_1_r1 off_target==0 | 通过 | 0 |
| hyb3m | attempt static_1_r1 test_seconds | 通过 | 20.13 |
| hyb3m | attempt static_1_r1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/static_1_r1_panel.png |
| hyb3m | attempt static_1_r1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/static_1_r1_scores.json |
| hyb3m | attempt static_2 status | 通过 | ok |
| hyb3m | attempt static_2 off_target==0 | 通过 | 0 |
| hyb3m | attempt static_2 test_seconds | 通过 | 20.12 |
| hyb3m | attempt static_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/static_2_panel.png |
| hyb3m | attempt static_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/static_2_scores.json |
| hyb3m | attempt translation_1 status | 通过 | ok |
| hyb3m | attempt translation_1 off_target==0 | 通过 | 0 |
| hyb3m | attempt translation_1 test_seconds | 通过 | 20.12 |
| hyb3m | attempt translation_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/translation_1_panel.png |
| hyb3m | attempt translation_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/translation_1_scores.json |
| hyb3m | attempt translation_2 status | 通过 | ok |
| hyb3m | attempt translation_2 off_target==0 | 通过 | 0 |
| hyb3m | attempt translation_2 test_seconds | 通过 | 20.13 |
| hyb3m | attempt translation_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/translation_2_panel.png |
| hyb3m | attempt translation_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/translation_2_scores.json |
| hyb3m | attempt rotation_1 status | 通过 | ok |
| hyb3m | attempt rotation_1 off_target==0 | 通过 | 0 |
| hyb3m | attempt rotation_1 test_seconds | 通过 | 20.14 |
| hyb3m | attempt rotation_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/rotation_1_panel.png |
| hyb3m | attempt rotation_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/rotation_1_scores.json |
| hyb3m | attempt rotation_2 status | 通过 | ok |
| hyb3m | attempt rotation_2 off_target==0 | 通过 | 0 |
| hyb3m | attempt rotation_2 test_seconds | 通过 | 20.14 |
| hyb3m | attempt rotation_2 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/rotation_2_panel.png |
| hyb3m | attempt rotation_2 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/hyb3m/rotation_2_scores.json |
| hyb3m | frozen-output 门禁 | 通过 | 命中 0 个 attempt |
| rec_rot | frozen sha training | 通过 | run中=818f0cc71b21 frozen=818f0cc71b21 |
| rec_rot | frozen sha lesson04_lamp_meshes.json | 通过 | run provenance 未记录该输入（frozen 文件本身在校验中查） |
| rec_rot | frozen sha lesson05_tracking.yaml | 通过 | run中=dbf28a283462 frozen=dbf28a283462 |
| rec_rot | frozen sha simulation.yaml | 通过 | run中=b49220453720 frozen=b49220453720 |
| rec_rot | binary 来自冻结目录 | 通过 | /home/minsu/RM/frozen/final_20261124_2045/training |
| rec_rot | run_summary ok | 通过 | attempts=1/1 |
| rec_rot | 无 training 重启 | 通过 | [] |
| rec_rot | run 未中止 | 通过 | None |
| rec_rot | 日志存在 aim.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/aim.jsonl |
| rec_rot | 日志存在 detections.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/detections.jsonl |
| rec_rot | 日志存在 io.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/io.jsonl |
| rec_rot | 日志存在 timing.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/timing.jsonl |
| rec_rot | 日志存在 gt.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/gt.jsonl |
| rec_rot | 日志存在 hits.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/hits.jsonl |
| rec_rot | 日志存在 run_summary.json | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/run_summary.json |
| rec_rot | attempt rotation_1 status | 通过 | ok |
| rec_rot | attempt rotation_1 off_target==0 | 通过 | 0 |
| rec_rot | attempt rotation_1 test_seconds | 通过 | 20.14 |
| rec_rot | attempt rotation_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/rotation_1_panel.png |
| rec_rot | attempt rotation_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/rotation_1_scores.json |
| rec_rot | attempt rotation_1 录屏解码 | 通过 | {"ok": true, "frames": 440, "fps": 20.0, "width": 1600, "height": 900, "duration_s": 22.0} |
| rec_rot | attempt rotation_1 mp4 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_rot/rotation_1.mp4 {"ok": true, "frames": 440, "fps": 20.0, "width": 1600, "height": 900 |
| rec_rot | frozen-output 门禁 | 通过 | 命中 0 个 attempt |
| rec_trans | frozen sha training | 通过 | run中=818f0cc71b21 frozen=818f0cc71b21 |
| rec_trans | frozen sha lesson04_lamp_meshes.json | 通过 | run provenance 未记录该输入（frozen 文件本身在校验中查） |
| rec_trans | frozen sha lesson05_tracking.yaml | 通过 | run中=dbf28a283462 frozen=dbf28a283462 |
| rec_trans | frozen sha simulation.yaml | 通过 | run中=b49220453720 frozen=b49220453720 |
| rec_trans | binary 来自冻结目录 | 通过 | /home/minsu/RM/frozen/final_20261124_2045/training |
| rec_trans | run_summary ok | 通过 | attempts=2/2 |
| rec_trans | 无 training 重启 | 通过 | [] |
| rec_trans | run 未中止 | 通过 | None |
| rec_trans | 日志存在 aim.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/aim.jsonl |
| rec_trans | 日志存在 detections.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/detections.jsonl |
| rec_trans | 日志存在 io.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/io.jsonl |
| rec_trans | 日志存在 timing.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/timing.jsonl |
| rec_trans | 日志存在 gt.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/gt.jsonl |
| rec_trans | 日志存在 hits.jsonl | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/hits.jsonl |
| rec_trans | 日志存在 run_summary.json | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/run_summary.json |
| rec_trans | attempt static_1 status | 通过 | ok |
| rec_trans | attempt static_1 off_target==0 | 通过 | 0 |
| rec_trans | attempt static_1 test_seconds | 通过 | 20.14 |
| rec_trans | attempt static_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/static_1_panel.png |
| rec_trans | attempt static_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/static_1_scores.json |
| rec_trans | attempt static_1 录屏解码 | 通过 | {"ok": true, "frames": 439, "fps": 20.0, "width": 1600, "height": 900, "duration_s": 21.95} |
| rec_trans | attempt static_1 mp4 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/static_1.mp4 {"ok": true, "frames": 439, "fps": 20.0, "width": 1600, "height": 900 |
| rec_trans | attempt translation_1 status | 通过 | ok |
| rec_trans | attempt translation_1 off_target==0 | 通过 | 0 |
| rec_trans | attempt translation_1 test_seconds | 通过 | 20.13 |
| rec_trans | attempt translation_1 面板截图 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/translation_1_panel.png |
| rec_trans | attempt translation_1 计分导出 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/translation_1_scores.json |
| rec_trans | attempt translation_1 录屏解码 | 通过 | {"ok": true, "frames": 440, "fps": 20.0, "width": 1600, "height": 900, "duration_s": 22.0} |
| rec_trans | attempt translation_1 mp4 | 通过 | /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045/runs/rec_trans/translation_1.mp4 {"ok": true, "frames": 440, "fps": 20.0, "width": 1600, "height" |
| rec_trans | frozen-output 门禁 | 通过 | 命中 0 个 attempt |

## 旧冻结基线 vs 最终 3m 对照（Δ = 新 - 旧）

DPS 为计分面板口径；pooled 为该场景全部有效 attempt 的均值±标准差；每 session 列给出 session 内 attempts 的 mean(best)。

| 场景 | 旧 session 明细 | 新 session 明细 | 旧 pooled DPS mean±std | 新 pooled DPS mean±std | Δpooled mean | Δsession best | acc 旧→新 |
|---|---|---|---|---|---|---|---|
| static | 3m_a: 88.41(88.42); 3m_b: 89.20(89.41) | 3m_a: 89.40(89.90); 3m_b: 89.65(89.89) | 88.81±0.42 | 89.53±0.41 | 0.72 | 0.48 | 100.00→100.00 (0.00) |
| translation | 3m_a: 75.50(76.50); 3m_b: 77.01(77.97) | 3m_a: 78.97(79.97); 3m_b: 73.29(76.55) | 76.26±1.24 | 76.13±3.73 | -0.13 | 1.99 | 93.10→95.78 (1.21) |
| rotation | 3m_a: 17.39(18.38); 3m_b: 18.38(18.87) | 3m_a: 17.89(18.89); 3m_b: 23.84(25.33) | 17.88±0.92 | 20.87±3.23 | 2.98 | 6.46 | 45.18→38.67 (-9.53) |

---

生成：python3 experiments/final_checks.py --final-dir /home/minsu/RM/hnurmvision_edu/experiments/final_20261124_2045
