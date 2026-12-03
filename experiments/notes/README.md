# experiments/notes — 测量与证据台账

本目录维护所有闭环实验的标签、代码版本、参数和结论链接，供 A/B 对照与最终验收报告直接引用。
只记录仿真；真值（gt.jsonl）只用于离线评估，不参与在线控制。

## 工具

| 文件 | 作用 |
|---|---|
| `experiments/bench.py` | 闭环运行器（唯一入口是 `experiments/run.sh`，负责 ROS2 环境）。一次调用 = 一个新仿真器 + 新训练进程。每 attempt 抓计分面板 PNG、F9 导出重试+计分窗口校验、training 崩溃重启、run.json/run_summary.json、进程组清理。`--sim-yaml` 指定训练二进制读取的 IO/标定配置（基线用冻结副本）。 |
| `experiments/analyze_run.py` | 单 run 离线分析 → `summary.json` + `summary.md`（分数/覆盖率/相位/诊断/时延/GT 关联/弹道分类/开火门控/可转化上界）。`--compare RUN_A RUN_B [...]` 输出同一口径对比表（compare.md/json）。 |
| `experiments/baseline_table.py` | 扫描 `<baseline>/runs/*/summary.json` 合并成 `matrix.md/json`（跨 session 重复性、每 attempt 明细、弹道与门控）。 |
| `experiments/final_report.py` | 最终验收报告：`--out DIR label=run_dir ...` 把多个条件的 summary 聚合成 final_report.md/json（条件清单、条件×场景汇总、每 attempt、弹道、验收检查、面板截图证据清单）。 |
| `experiments/gt_logger.py` | 被动 /tf 真值日志（仅评估用）。 |
| `experiments/make_work_copy.sh` | 给成员生成隔离工作副本（共享仿真器/接口/资产）。 |

## 统一口径（写报告时请引用）

1. **计分**：只用仿真器计分面板（DPS/命中率/shots/hits/off_target/test_seconds）。每次 attempt 的面板截图在 run 目录 `<scene>_<attempt>_panel.png`。
2. **DPS 噪声**：3m 旋转单轮 42-55%，跨 4 attempts 约 42-48%；单轮 DPS 不足以判 A/B，建议用「多次 attempt 的 best/mean」+「可转化上界 DPS」。
3. **GT 坐标**：`gt.jsonl` 的 /tf 已是 map 系，armor_N = 装甲板 CENTER，odom = 云台原点；训练程序 IMU 稳定系目标位置 = armor_map − odom_map（map 轴）。**GT CENTER ≠ 真实板面中心**：实测弹着点相对 GT CENTER 有约 6cm 系统偏移（3m 场景），所以绝对位置/距离只作参考，**相对运动/圆轨迹/时序**可信。
4. **仿真时钟对齐**：hits.jsonl 的 sim t 用「最后一条 diagnostics 与最后一条 /tf 的 epoch 差」给粗估，再用移动靶（平移/旋转）的 Armor 命中点到最近 GT 装甲板 CENTER 的最小距离在 ±0.6s 内细化（2ms 步长）。无移动靶 Armor 命中的 run 会跳过细化并告警——这类 run 的「到 GT 中心距离」不可信，terminal kind 仍有效。
5. **弹道分类**：hits.jsonl 的 launch/segment/impact 为 Bevy 世界系，map = (−Bevy z, −Bevy x, Bevy y)。逐发 terminal kind：Armor/Body/Environment/QueryFailure/Expired/Unresolved。到 GT CENTER 的距离按真实 Armor 命中估计的系统偏移修正后分近失(<4cm)/擦边(4-8cm)/远失(>8cm)。
6. **QueryFailure（QF）**：只在旋转靶大量出现（3m 冻结基线 41-50% 发射），其轨迹终点到 GT CENTER 的中位距离与真实 Armor 命中几乎相同 → 归类为「疑似 swept 判定的数值失败、潜在命中」，**单列**；「可转化上界」把它按推断计入，必须注明是推断。
7. **可转化上界 DPS** = (Armor 命中 + QF 可转化 + Body 可转化) × 10 / test_seconds；QF/Body 可转化阈值 = 该 attempt 真实 Armor 命中「修正后最近距」的 p90。
8. **开火门控**：io.jsonl 直接记录 can_control/can_fire/settled/各子项；settled 的容差在冻结二进制里来自编译默认值（simulation.yaml 无 fire_* 键），analyze 会用 io.jsonl 反推最一致的一组容差/规则（一致率 0.87-0.95），因此 settled 子原因分解是**近似**，告警会写进 summary。
9. **面板截图**：GStreamer ximagesrc 抓真实 X11 窗口像素（复制自既有验收脚本 snapshot()，未改 submission）。

## Run 台账

| 标签 | 目录 | 日期 | 距离 | 场景×attempts×秒 | 训练二进制 sha256 | tracking sha256 | 结论/备注 |
|---|---|---|---|---|---|---|---|
| smoke | `/tmp/infra_smoke_1`（临时） | 2026-11-24 | 3m | static×1×6s | c2d1d7a0（冻结） | e394e7d0 | bench 加固冒烟：56/56 100%，DPS 91.29，面板截图+run.json/run_summary 正常 |
| 3m_a | `experiments/baselines/20261124_2001/runs/3m_a` | 2026-11-24 | 3m | 3 场景×2×20s | c2d1d7a0（冻结） | e394e7d0 | static 88.4/100%；translation 76.5/92.8%；rotation 16.4/42.3% 与 18.4/48.1% |
| 3m_b | `experiments/baselines/20261124_2001/runs/3m_b` | 2026-11-24 | 3m | 3 场景×2×20s | c2d1d7a0（冻结） | e394e7d0 | 重复性：static 89.4/100%；translation 78.0/92.9%；rotation 17.9/43.4% 与 18.9/45.2% |
| 3m 汇总 | `experiments/baselines/20261124_2001/` | 2026-11-24 | 3m | 2 session | 同上 | 同上 | `matrix.md`：跨 session best DPS static 88.91±0.50 / translation 77.24±0.74 / rotation 18.63±0.25；off_target 全 0 |
| rot_frozen01 | `/tmp/rot_frozen01`（lead 临时） | 2026-11-24 | 3m | rotation×2×20s | c2d1d7a0（冻结） | e394e7d0 | 对照基线：DPS 19.89/18.87，acc 44.9/43.7%，QF 38/41 |
| rot_new01 | `/tmp/rot_new01`（lead 临时） | 2026-11-24 | 3m | rotation×2×20s | 72e4355d | ffc9d28f | 跟踪+火控改动：DPS 24.86/27.32（+7.4 best），ctrl 82.7→83.4%，reacq 109/104，QF 51/45 |
| rot_new02 | `/tmp/rot_new02`（lead 临时） | 2026-11-24 | 3m | rotation×2×20s | 01096789 | ffc9d28f | +伪配对抑制：DPS 20.86/27.32（方差大），rotation_1 acc 32.8%、QF 72 → 需单看 |
| full_new03 | `/tmp/full_new03`（lead 临时，**失败实验：检测放宽**） | 2026-11-24 | 3m | 3 场景×2×20s | 48b7ba8c | ffc9d28f | 灯条配对 horizontal 下限 1.2→0.9 后把场地围栏/立柱竖直灯带配成「近距离伪装甲」（PnP ~1.38m，位置 (-0.18,-1.38,0.05) 全窗口冻结），跟踪锁死假目标 → rotation 179/178 发全 Environment、0 命中，translation LOST 52-62%。**该改动已回退**（恢复 1.2 + 大板拒绝 RM_ARMOR_SIZE_POLICY=small）。结论：检测阈值对背景伪配极敏感，列入报告风险/失败实验。证据：`experiments/notes/evidence/full_new03_regression_20261124.json` |
| 旋转 A/B 对比 | `experiments/baselines/20261124_2001/rotation_ab_compare/compare.md` | 2026-11-24 | 3m | rotation | — | — | frozen01/new01/new02 三 run 同口径对比（`analyze_run.py --compare` 生成） |

## 最终验收证据（final freeze 2026-11-24 20:45，v3）

冻结目录：`/home/minsu/RM/frozen/final_20261124_2045/`（training **818f0cc71b21b02d3aef4bdb7592d5677552227353735558bf62bbe43f03b691**；
tracking **dbf28a283462adbd05d81c5c68fc9aa1f8bdb832f2530070d4388678423fa502**（aim_lead_ms 5 / fire_stable_frames 0 / confirm_frames 2）；
simulation.yaml **b492204537201357bbd6be797ce89fa1e8a5c5bc9b96c38b2ea798c77324a9b8**（c2g 修正）；含 SHA256SUMS + source snapshot）。
最终证据目录：`experiments/final_20261124_2045/`
- `final_report.md / final_report.json`：条件×场景最终报表（含每 attempt、弹道、验收检查、面板/录屏证据清单、口径备注）
- `final_checks.md / final_checks.json`：验收检查（278 项）与旧基线 Δ 表
- `runs/<tag>/`：每个 run 的完整日志、每 attempt 面板 PNG、scores/timing、provenance、run.json
- 录屏：`runs/rec_rot/rotation_1.mp4`（44.07%/DPS 25.82）、`runs/rec_trans/static_1.mp4`（97.02%/DPS 80.95）、`runs/rec_trans/translation_1.mp4`（91.03%/DPS 70.53）；OpenCV 解码校验通过（1600×900、20fps、约22s）

| run | 场景/距离/后端 | attempts(ok) | 每 session best/mean DPS | 备注 |
|---|---|---|---|---|
| 3m_a | 3m 三场景 / opencv | 6/6 | static 89.90/89.40；translation 79.97/78.97；rotation 18.89/17.89 | 100/100 静止无回归 |
| 3m_b | 3m 三场景 / opencv | 6/6 | static 89.89/89.65；translation 76.55/73.29；rotation 25.33/23.84 | rotation 跨 session 方差大 |
| far45 | 4.5m static / opencv | 2/2 | 88.49/87.20（acc 100/98.6） | — |
| far6 (far6b) | 6m static / opencv | 2/2 | 69.52/65.55（acc 94.59/90.51，can_fire 57%） | 首个 far6 run 因 scoreboard 计时 24.6s 被判无效，已由 far6b 替代；far6 保留为失败证据 |
| hyb3m | 3m 三场景 / hybrid | 6/6 | static 89.98/89.20；translation 83.51/82.98（98.2%）；rotation 29.30/27.81（46.5/41.4%） | static_1 首窗口计时异常被重试；hybrid 需 CUDA pose worker |
| rec_rot | 3m rotation / 录屏 | 1/1 | 25.82/25.82 | 演示证据（1 attempt） |
| rec_trans | translation+static / 录屏 | 2/2 | translation 70.53；static 80.95 | 演示证据（每场景 1 attempt） |

关键结论（报告引用）：
- 旧冻结基线（baselines/20261124_2001，4 attempts/场景）→ 最终 opencv（3m_a+3m_b，4 attempts）pooled DPS：
  static 88.81±0.42 → 89.53±0.41（+0.72）；translation 76.26±1.24 → 76.13±3.73（基本持平，acc 93.10→95.78）；
  rotation 17.88±0.92 → 20.87±3.23（+2.98，但方差增大、acc 45.18→38.67%）。
- hybrid 明显优于 opencv final：translation 98.2% vs 91.9-95.8%、rotation 46.5/41.4% vs 33.9-39.8%，DPS rotation 29.3/27.8 vs 18.9-25.3。
- 旋转机制：QF 仍是主要损失（final opencv rotation 每 attempt QF 约 50-70 发，可转化上界 DPS 30-39 vs 实际 18-25）；提升主要来自持续输出（can_fire%/launch/s）而非单发精度。
- 6m 静止：can_fire 仅 57%、launch/s 7.1，是远距离主要瓶颈之一（检测/火控门限）。

## 失败实验 / 风险（报告需要对读者如实记录）

| 实验 | 日期 | 改动 | 观测 | 结论 |
|---|---|---|---|---|
| full_new03 检测放宽 | 2026-11-24 | 灯条配对 horizontal 下限 1.2 → 0.9 | 背景围栏/立柱竖直灯带被配成「近距离伪装甲」(PnP ≈1.38m)，跟踪器全窗口锁死同一假目标；rotation 0 命中（全 Environment），translation LOST 52-62% | 已回退；检测阈值对背景伪配极敏感，必须保留大板拒绝/尺寸策略并做全场景回归 |
| new02 伪配对抑制 | 2026-11-24 | 检测伪配对抑制 | rotation_1 acc 32.8%、QF 72（vs rotation_2 46.2%/43）；rotation_1 重捕 53 次 | 疑似换板过渡帧丢检→重捕更频繁→不利姿态开火；待 lead 用主线（c2g 外参 + aim_lead=25ms）2 session 复评 |
| 历史基线对比口径 | 2026-11-24 | — | 交接文档 39-44% 与今日 42-55% 差异来自单轮方差/窗口时长 | 不当作改动效果；一律用多 attempt + 上界 DPS |

## 回归门禁（analyze_run.py 自动告警）

- 每个 **translation/rotation** attempt 统计 aim.jsonl 的 target position 唯一值/命令唯一值；若唯一值 < max(5, 帧数×5%) 则在 summary.md/compare.md 的 warnings 里告警「tracking/command output is not updating」。static 靶不动，位置/指令恒定为正常，不告警。
- 情形：背景伪配锁定假目标（full_new03）、跟踪状态冻结、日志缓存等，都会触发；此类 run 的 accuracy/aim-error 结论无效。
- 另：无移动靶 Armor 命中时，仿真时钟细化会被跳过并告警，此时「到 GT 中心最近距离」不可信，terminal kind 仍有效。

## 最终验收证据计划（草案，待 lead 确认）

见 `experiments/notes/final_acceptance_plan.md`：条件清单、命令、目录结构、report 生成方式（report 工具已实现为 `experiments/final_report.py`）。最终 run 用主线集成版二进制+冻结配置快照，全部 --lock 串行、每 attempt 面板截图、关键场景可选录屏。

## 常用命令

```bash
# 基线 run（冻结副本，务必 --lock 串行）
bash experiments/run.sh --out experiments/baselines/<ts>/runs/<tag>   --scenes static,translation,rotation --seconds 20 --attempts 2   --binary /home/minsu/RM/frozen/baseline_20261124_1934/training   --tracking /home/minsu/RM/frozen/baseline_20261124_1934/configs/lesson05_tracking.yaml   --sim-yaml /home/minsu/RM/frozen/baseline_20261124_1934/configs/simulation.yaml   --lock --images

# 分析 / 汇总
python3 experiments/analyze_run.py experiments/baselines/<ts>/runs/<tag>
python3 experiments/analyze_run.py --compare RUN_A RUN_B --labels A,B --out /tmp/compare
python3 experiments/baseline_table.py experiments/baselines/<ts>
```

## 纪律

- 全局 `flock /tmp/rm_closedloop.lock`（bench `--lock`）串行；不要绕过它直接起 daedalus/training（同一 ROS_DOMAIN_ID 会互相污染云台命令和分数）。
- 基线只用冻结副本二进制；主仓库 build-exp/training 含实验性改动，不能用于基线。
- 仿真器关闭 SIGABRT 是已知怪癖（分数已导出则不影响，run_summary.json 的 notes 会注明）。
- 失败/异常结果保留，不删除目录；每个 run 目录含 provenance.json（argv + 全部输入 sha256）。