# 2026-12-05 DPS 优化证据包

本目录是 `final-20261205` 冻结版的实验证据（完整报告见仓库根 `20261205_DPS优化实验记录.md`）。

- `ab_translation/`、`ab_rotation/`、`ab_near/`、`ab_far/`：`experiments/ab_eval.py` 配对 A/B
  （base = 冻结二进制 a29f8919；cand = 新二进制 + RM_MOTION_VALID_HORIZON_MS=260）。
  每份含 `AB_REPORT.md`（判定与差值）与 `ab_result.json`（逐 attempt 原始数）。
- `final_A_session1/`、`final_A_session2/`：采纳版（A · OpenCV）全模型验证两轮，
  每项 2 attempts 的 `*_scores.json` 与 `run_summary.json`。
- `final_B_hybrid/`：同口径 B · Hybrid 参考验证（用于 A/B 线对比）。

结论摘要：
- 平移 A/B：Δbest +3.97、Δmean +2.86 DPS，命中率 95.4% → 97.5%，PASS。
- 旋转 A/B：Δmean +0.62，PASS；近静止 PASS（完全一致）；远静止 3 rounds PASS。
- 最终全模型（best-of-2）：A 两轮加权 89.66 / 90.75；B 89.44；A 跨会话最好组合 91.05。
