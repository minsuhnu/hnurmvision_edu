# hybrid 线跟踪配置（`configs/lesson05_tracking_hybrid.yaml`）——当前事实（2026-11-27）

> **状态**：本文原是 2026-11-26 之前对 hybrid 专用 yaml 的说明。2026-11-27 主干已合入
> W2 提交 `2d6602d`（恢复 target_filter/history/max_range 的 YAML 读取、清理 hybrid yaml），
> 本文按该提交之后的代码事实重写；历史结论保留在 §3 仅供追溯。
> 最终验收口径以 [2026-11-26 验收报告](final_acceptance_report_20261126.md)、
> [2026-11-27 冻结复测包](../submission/final_acceptance_20261127/README.md) 与
> [整改状态表](fix_status_20261127.md) 为准。

## 1. 当前事实（round23-fixes，含 W2 `2d6602d` 之后）

1. **`target_filter.*` 已接线**：`src/lesson04_runtime.cpp:485-507` 从 YAML 读取五项并做
   fail-closed 校验，启动时 stderr 打印生效值（`[tracking] target_filter lateral=... depth=...`，
   `src/lesson04_runtime.cpp:516`）。因此：
   - hybrid yaml 的 `depth_sigma_mm` 已按 2026-11-27 A/B 回退为 **350**（与 opencv 一致）：
     600 在接线后首次真正生效时的实测（远静止 mean 87.45 vs 350 的 88.65、平移 82.20 vs
     82.73）不支持历史假设，已采纳 350（commit `48cfa08`）；
   - opencv 主 yaml 的取值（lateral 20 / depth 350 / accel 3.0 / max_gap 300 / outlier 80）
     与旧代码默认值一致 → **opencv 线行为不变**。
2. **运动模型历史窗已可配**：`motion_model.history_ms`（`src/lesson04_runtime.cpp:326-330`
   解析，默认 1600 ms 保持历史行为）。`sinusoid_window_ms=2600` 只有在 `history_ms>=2600`
   时才真正拉长拟合窗；当前两线都显式 `history_ms: 1600`，故 2.6 s 窗仍被截断到 1.6 s，
   属"机制已就绪、A/B 未做"。f03332a 宣称的"2.0→2.6 提升平移 94.2% vs 91.2%"仍不能
   归因于该参数。
3. **`max_target_range_m` 已实现**：启动解析并校验（`src/lesson04_runtime.cpp:509-515`），
   超出量程的观测直接 miss（`src/lesson04_runtime.cpp:889-892`，diagnostic
   `observation beyond max target range`）。当前 YAML 为 8.0 m，对 3–6 m 考核包线无影响；
   "声明了 8 m 但没实现"的问题已关闭。
4. **hybrid yaml 与主 yaml 仍有漂移**（`2d6602d` 已删重复 key、补 history_ms）：

   | 配置项 | opencv 主 yaml | hybrid yaml | 状态 |
   |---|---|---|---|
   | `target_filter.depth_sigma_mm` | 350（:141） | 350（:127，A/B 后回退） | 2026-11-27 A/B：600 无收益，已对齐 |
   | `motion_model.max_error_mm` | 80（:117） | 60（:100） | 未同步；round20 已证明 60 会让平移靶 7–16% 的帧退化为"无模型" |
   | `motion_model.sinusoid_window_ms` | 2600（:109） | **缺失**（代码默认 2000） | 两线运动模型拟合窗不同 |
   | `motion_model.history_ms` | 1600（:113） | 1600（:102） | 已显式对齐（均保持历史行为） |
   | `coast_static_ms` | 100（:149） | 250（:117，重复 key 已删） | 两线静态 coast 不同（250 是历史实际生效值） |

5. **归档证据仍不能证明 hybrid yaml 更好**：`submission/` 下 19 条 `detector=hybrid` 的
   run_summary 全部使用 `configs/lesson05_tracking.yaml`（16 条显式、3 条走 bench 默认），
   0 条使用 hybrid yaml（见 [策略审计](strategy_audit.md) §4）。历史 depth 600 A/B 发生在
   参数未生效的 8394485–2d6602d 区间，只能解释为会话噪声；现在参数已生效，必须按固定协议
   重跑 A/B 才能下结论。
6. **hybrid 的定位不变**：两线控制链路相同，hybrid 只追加 NN 编号分类，且 class_id/confidence
   在控制链路**没有消费者**（`lessons/lesson04_tracking.cpp:602-605`；[策略审计](strategy_audit.md) §0）。
   11-26 现场复测 hybrid 四项均不优于 opencv（加权 DPS 65.66 vs 70.69），
   正式计分推荐 opencv 线（[验收报告](final_acceptance_report_20261126.md) §4.4、
   [README:80-81](../README.md)）。

## 2. 待验证 / 待办（主控与本轮整改共同跟踪，结果回填 fix_status）

| # | 项 | 状态 | 建议 |
|---|---|---|---|
| 1 | hybrid `depth_sigma=600` 公平 A/B | **已完成（600 被否决）** | 2026-11-27：同二进制、hybrid 检测器、各 2 attempts；async 模式下远静止 88.65(d350) vs 87.45(d600)、平移 82.73 vs 82.20 → 采纳 350 |
| 2 | `history_ms=2600` vs `1600`（让 sinusoid 2.6 窗真正生效）的 A/B | 待 A/B | 平移项；结果写入 [fix_status_20261127.md](fix_status_20261127.md)（W2 的 yaml 注释已指向该文件） |
| 3 | hybrid yaml 同步 `max_error_mm`、补 `sinusoid_window_ms`；`coast_static_ms` 250 vs 100 | 部分完成 | W5 旋转预筛键已与 opencv 对齐（`48cfa08`）；`max_error_mm` 60 与 `coast_static_ms` 250 保留为 hybrid 线历史值（未做 A/B，不作结论） |
| 4 | bench/run_assessment 按线传 yaml 并在 provenance 记录解析后 yaml 哈希 | 待做 | 否则 B 线证据不可复算 |
| 5 | 正式计分线选择 | 已定 | opencv（不依赖 GPU/权重，且本轮四项不劣于 hybrid） |

在 1–4 完成前：hybrid yaml 只可用于**受控 A/B**，不得把其历史成绩混入归档矩阵；正式计分/归档
仍用主 yaml + opencv 线（或按 A/B 结论明确标注）。

## 3. 历史记录（2026-11-26 之前，勿当结论引用）

原文结论（保留供对照）：

- 声称 hybrid 平移差距来自俯仰/距离误差（Environment 命中 17/16 发，opencv 只有 3–5 发）；
- 声称把 `target_filter.depth_sigma_mm` 从 350 调到 600 后，hybrid 平移 4.5 m 从
  80.8/77.8%（DPS 67.4/64.9）提升到 86.7/84.9%（DPS 71.9/70.4）；
- 声称两个配置文件"只差一行 depth_sigma，其余完全一致"。

失效原因（两条独立证据）：
1. 参数在 8394485–2d6602d 区间**从未被读取**（`lesson04_runtime.cpp` 当时恒用
   `TargetFilterParameters{}` 默认值），期间所有"depth 600 vs 350"差异只能是会话噪声；
2. 归档证据**从未按 hybrid yaml 运行**（全部走主 yaml），没有可复算依据。

结论：上述历史数字不能作为配置因果证据；`2d6602d` 之后参数已生效，需按 §2 重跑 A/B。

## 4. 当前正确用法

- 正式计分/归档：opencv 线，跟踪配置固定 `configs/lesson05_tracking.yaml`；
- hybrid 演示：显式 `--detector hybrid`，跟踪配置默认也用主 yaml（与 `experiments/bench.py`、
  `experiments/run_assessment.sh` 的默认一致，证据可比）：

```bash
bash experiments/run.sh --out DIR --detector hybrid \
  --tracking configs/lesson05_tracking.yaml --sim-yaml configs/simulation.yaml ...
```

- 受控 A/B（depth/history 参数）才使用 hybrid yaml，并且必须在 run_summary/provenance 记录
  detector、tracking yaml 哈希与启动 stderr 的生效参数。
- 2026-11-27 冻结复测的统一入口：`bash scripts/run_final_acceptance_20261127.sh OUT`
  （默认两模式 × near/far/motion 三会话；见复测包 README）。
