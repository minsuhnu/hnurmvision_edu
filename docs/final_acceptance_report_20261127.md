# 双策略自瞄整改验证报告（2026-11-27）

- **背景**：依据 [2026-11-26 验收报告](final_acceptance_report_20261126.md) §7–§9 的问题清单，对 opencv / hybrid 双策略做全面整改与 A/B 验证。
- **铁律**：不违反官方规则（不改仿真器计分/物理、不用 GT 在线控制、计分期间不人工干预）；任何改动不得降低 DPS/命中率/稳定性；被数据证明退步的改动一律回退（保留代码与开关，默认关闭）。
- **基线与候选**：
  - 基线：f03332a（/tmp/training_baseline_f03332a，SHA-256 157830322f8d268000d01e33ce1dd4e081ab59e8b4e8725810f0f8411b7f97d1）
  - 候选：分支 round23-fixes，HEAD 见 §8；集成构建 /tmp/training_final_r1（SHA-256 d70b2bc5ff191d13fbec34028671698e4d091bbe1756c706dbddf8609a1bed38）
- **方法**：同机、同仿真器、单会话串行（全局 flock）、bench 闭环（F6/F7/F9 + 面板截图 + 录屏 + GT 遥测），每 session 2 attempts × 20 s；A/B 两臂交替/同批次对跑；判据见 §2。
- **结论**：**P0 崩溃已关闭；官方四项在 8 个会话、16 次有效 attempt 中全部完成且 0 崩溃；opencv 加权 DPS 71.73 → 75.11、hybrid 69.24 → 75.91（当日基线 → 候选，best-of-2 口径），且延迟、旋转覆盖率、hybrid 尾延迟同步改善。**

---

## 1. 整改总览（P0/P1/P2）

| 编号 | 问题（11-26 验收） | 整改 | 状态（2026-11-27） |
|---|---|---|---|
| P0-1 | 训练进程 SIGSEGV（src/lesson04_runtime.cpp:770 空指针 selected） | guard + predict_target 保护 + bloom 回归脚本（93dd382） | **已修复并验证**：bloom=0.5 回归通过、最终矩阵 0 崩溃、4 个历史 core 同点已确认根因 |
| P0-2 | 归档四项矩阵与最终二进制不一致 | 重新构建 final_matrix 8 会话证据（含面板/录屏/逐发 trace） | **已完成** |
| P0-3 | 现场配置未冻结 | 启动 stderr 打印生效参数 + 证据包 SHA256SUMS + 冻结清单 | **已完成** |
| P1-4 | 配置未生效/双线漂移（C1–C5） | target_filter/history_ms/max_target_range 接线（2d6602d）；hybrid yaml 清理/对齐；depth 600 A/B 否决回退 350 | **已修复并验证** |
| P1-5 | 旋转模型覆盖率低 | W5 观测一致性预筛（距离/圆内/连续越界）+ 450 ms latch（8746203，默认采纳 2edf543） | **已改进并验证**（+19~27pt 覆盖率，旋转 DPS +6.9） |
| P1-6 | 实时链路余量（发布等待 7–11 ms、processing>16.7 ms） | W3 completion-wake + 输入帧 republish（47b233a + a726b5c）；mesh 降本开关（默认关，mesh10 因旋转回退被否决） | **已改进并验证**（result_age p99 −18~−95 ms，四项不降） |
| P2-7 | hybrid 尾延迟（p99 158–178 ms） | W4 异步分类 worker + TTL 缓存（9fb24b2） | **已改进并验证**（hybrid far +10.4、trans +6.0、rot +14.2 mean DPS，p99 −57~−94 ms） |
| P2-8 | 文档/证据一致性 | W8 文档清理（e5aff98） | **已完成** |
| P2-9 | 长缺口（hybrid 数据迭代、EKF、每板半径、近远包线） | 近远包线：W6 可选 fallback 已实现（默认关；本轮 2 m 未复现旧故障，不默认开启）；hybrid 重训/EKF/每板半径**明确不做**（无收益证据/风险高，答辩说明） | **部分完成/明确取舍** |

## 2. 验收判据（与 11-26 报告一致）

- 官方口径：每项 2 attempts × 20 s 取高；DPS = 有效伤害/时长；权重 20/20/25/35；正式分需同场 P90 归一化（本报告给投影）。
- 整改附加判据：全项不允许训练 SIGSEGV/无效 attempt/槽位串扰；性能改动必须给出 processing/result_age 实测改善；旋转项以非 QF 几何命中率/控制率/rotation_used 覆盖率为主判据（面板 DPS 受 QF 抽签影响）。

## 3. 最终官方四项（2026-11-27，default 配置，2×20 s，best of 2）

| 项（权重） | opencv best/mean DPS | opencv 命中率 best/mean | hybrid best/mean DPS | hybrid 命中率 best/mean |
|---|---:|---:|---:|---:|
| 静止 3 m（20） | 90.89 / 90.64 | 100% / 100% | 90.88 / 90.88 | 100% / 100% |
| 静止 6 m（20） | 90.97 / 82.51 | 100% / 96.0% | 90.40 / 90.19 | 100% / 100% |
| 平移 4.5 m（25） | 87.48 / 84.72 | 98.3% / 95.5% | 83.44 / 83.44 | 94.9% / 94.6% |
| 旋转 4.5 m（35） | 48.18 / 48.18 | 62.6% / 62.2% | 53.69 / 50.45 | 71.1% / 66.8% |
| **加权 DPS（20/20/25/35，best）** | **75.11** | | **75.91** | |

### 3.1 与同日基线对比（同一协议，best-of-2）

| 项 | opencv 基线 → 候选（best DPS） | 变化 | hybrid 基线 → 候选（best DPS） | 变化 |
|---|---:|---:|---:|---:|
| 静止 3 m | 91.41 → 90.89 | −0.52（噪声内） | 89.90 → 90.88 | +0.98 |
| 静止 6 m | 88.42 → 90.97 | **+2.55** | 82.45 → 90.40 | **+7.95** |
| 平移 4.5 m | 83.95 → 87.48 | **+3.53** | 79.96 → 83.44 | **+3.48** |
| 旋转 4.5 m | 42.22 → 48.18 | **+5.96** | 42.22 → 53.69 | **+11.47** |
| **加权** | 71.73 → **75.11** | **+3.38** | 69.24 → **75.91** | **+6.67** |

- 16/16 官方 attempt 全部有效，无崩溃、无槽位串扰。
- 相对 11-26 验收报告（opencv 70.69 / hybrid 65.66），加权分别 +4.42 / +10.25。
- 唯一"下降"是 opencv 近静止 best −0.52（mean 90.64 vs 90.66，实际持平；基线 best 91.41 为偏高抽签）；其余 7 项全部提升。
- 静止 6 m 的 opencv mean 被一次 74.06 DPS 的弱 attempt 拉低（best 90.97 高于基线 best 88.42）；专项复测见 §4.6。

### 3.2 量化得分投影（DPS_ref 未知，三种参考口径）

| 参考口径 | opencv /100 | hybrid /100 |
|---|---:|---:|
| 本轮双策略最好（self：90.89/90.97/87.48/53.69） | 96.4 | 98.7 |
| 本机历史最好（91.88/90.97/88.40/45.93） | 99.5 | 98.3 |
| 理论/环境上限（100/100/100/66） | 83.8 | 85.6 |

> 正式分仍由考核当天同场 P90 决定；hybrid 投影更高但依赖 CUDA/权重/仓库外模型，正式计分仍建议 opencv（见 §7）。

## 4. 逐项整改与 A/B 证据

### 4.1 P0 崩溃修复（W1，commit 93dd382）

- 根因：PnpPose model_pose{selected->...} 在全部 PnP 候选被过滤时解引用空指针；bloom=0.5 100% 复现，4 个 core 同一指令（fault addr 0x38、rdx=0）。
- 修复：if (!selected) { diagnostic="no feasible PnP candidate"; return miss(s,t); } + predict_target 保护。
- 验证：experiments/regression_crash_bloom.sh 在最终构建通过：ok=true、runner_rc=0、training_returns=[]、attempts=2、restarts=0；最终矩阵 8 会话 0 崩溃；bloom hybrid 0 发但**不再崩溃**（graceful degradation）。
- 该修复不改变正常场景路径（16 次官方 attempt 全部正常）。

### 4.2 实时发布链路（W3，commit 47b233a + a726b5c）

三臂同二进制（final_r1）、仅 env 切换，opencv，各 2 attempts（完整数据见 fix_ab_results §4）：

| 臂 | near mean DPS | trans mean DPS | rot mean DPS |
|---|---:|---:|---:|
| legacy（RM_PUBLISH_WAKE=0） | 90.89 | 79.75 | 53.89 |
| 单发（RM_PUBLISH_REPUBLISH=0） | 86.92（回退） | 78.01 | 42.72 |
| **默认（wake+republish）** | 90.68 | **82.23** | **55.15** |

- 关键发现：仿真器 10 Hz 射频冷却按"收到的消息"量化；只在新结果发布会让消息间隔 28 ms → 发射间隔被量化到 ~112–117 ms（少 ~5% 发射）。republish 恢复 10–15 ms 消息节奏，同时保留"结果完成即发布"。
- 延迟收益（final vs 基线，result_age p99）：opencv −18.7/−34.9/−31.0/−34.8 ms（near/far/trans/rot）；hybrid −38.8/−62.6/−56.8/−94.4 ms；processing p50 最多 −14.2 ms。
- mesh 精修降本 arm（MAX_ITERATIONS=10）：平移 +4.5 但旋转 −5.9 → **否决**，默认保持 20（保留开关供现场）。

### 4.3 旋转靶覆盖率（W5，commit 8746203，默认采纳 2edf543）

| 指标 | main（旧） | cov（候选） |
|---|---:|---:|
| 旋转 best/mean DPS | 44.74 / 42.98 | **52.14 / 49.91** |
| 旋转命中率 best/mean | 58.8 / 57.6% | **66.5 / 64.4%** |
| rotation_used 覆盖率 | 56.3 / 51.4% | **75.7 / 78.5%** |
| 非 QF 几何命中 | 87.2 / 86.4% | **88.0 / 90.5%** |
| 平移负向（mean DPS） | 85.92 | 84.96（噪声内；rotation_used 未增加） |

根因：观测流混入 8–15 m 远物假装甲污染相位拟合（phase_residual 门占 50–55%），不是样本不足。修法：算 los 前按距离一致性剔除 + 圆内一致性 + 连续越界判据 + latch 参数化。hybrid 同链路已对齐（48cfa08）。

### 4.4 hybrid 异步分类（W4，commit 9fb24b2）

| 场景（hybrid） | async d350 | sync d350 | 变化 |
|---|---:|---:|---:|
| 远静止 best/mean DPS | **90.89 / 88.65** | 87.98 / 86.21 | +2.44 mean |
| 平移 best/mean DPS | **85.92 / 82.73** | 81.45 / 80.95 | +1.78 mean |
| 旋转 best/mean DPS | **55.13 / 51.41** | 50.21 / 48.70 | +2.71 mean |

- 神经网络编号分类移出控制路径（单 worker + TTL 缓存），控制立即返回 opencv 几何；编号仅预览/日志（控制链路无消费者）。
- depth_sigma=600 在接线后首次真正生效：远静止 87.45 vs 350 的 88.65、平移 82.20 vs 82.73 → **回退 350**（历史结论被数据否决）。

### 4.5 配置接线（W2，commit 2d6602d）

- target_filter.* / history_ms / max_target_range_m 从 YAML 真正生效；opencv 取值=旧默认（行为不变），启动 stderr 打印生效参数（每次 run 的 training.log 前两行可查）。
- sinusoid_window 2.0/2.6 在 history_ms=1600 下仍等价；A/B 后已把 history_ms 调到 2600（平移 best 87.99 vs 83.36），正弦窗首次真正覆盖 0.83 周期，官方平移证据已用 2600 复跑。
- 对 3–6 m 官方项无影响（配对核验差异均在会话噪声带内）。

### 4.6 近远包线（W6，commit 9fa2f9b，默认关）

- 11-26 报告称 2 m 时 mesh 精修全拒绝 → 0 发射；本轮在最终构建上复测：2 m fallback OFF 时 100% 命中/DPS 90.52–91.29，ON 时 100%/90.52–91.84，**旧故障未复现**（旧会话为退化抽签）。
- W6 近似位姿 fallback 仍保留为 2.5 m 内退化场景的现场应急开关（YAML mesh_refine_fallback，默认 false）；3 m/6 m 用 ON 配置复测 100%。
- 7.5 m：仍超出检测可靠包线（hybrid 7 发 0 中），作为限制记录；max_target_range_m=8.0 已接线为防御性门控。

### 4.7 补充 A/B：静止 6 m、history 窗口、display 口径、2 m 专项

**(a) 静止 6 m 专项**（当日矩阵出现一次 74.06 DPS 弱 attempt）

| 臂 | 4 attempts DPS（2 sessions） | mean |
|---|---|---:|
| 基线二进制 | 75.00 / 80.96；83.93 / 90.46 | 82.59 |
| 最终构建 | 89.89 / 90.89；87.97 / 89.41 | **89.54** |

→ 差异来自会话抽签（基线也有 75/80 的弱会话）；最终构建 4 attempts 均值 +6.95，官方 best-of-2 口径 90.97 vs 88.42（+2.55）。矩阵中的 74.06 是单次退化 attempt，不构成系统回退。

**(b) history_ms 1600 vs 2600（平移，各 2 attempts）**：1600 mean 81.17 / best 83.36；2600 mean 84.71 / best 87.99 → 采纳 2600。

**(c) display=true vs false**：display=false 下训练处理正常（aim.jsonl 1713 帧、检测正常），但 timing.jsonl 只在 display 分支内写导致 bench 超时；本轮未取得可判定闭环数据，**不改变计分口径**，建议下一轮把 timing 写点移出 display 分支后再 A/B。

**(d) 2 m 专项**：最终构建 fallback OFF/ON 均 100%；基线二进制当日 2 m 也 100%（137/138，DPS 90.62/91.19）→ 11-26 的 2 m 全 LOST 属退化会话，不是稳定故障；W6 fallback 保持默认 OFF 作为应急开关。

## 5. 稳定性与环境

- **最终矩阵 8 会话 / 16 attempts：0 训练 SIGSEGV、0 无效 attempt、0 槽位串扰**；仿真器关闭 SIGABRT 仍存在（Daedalus 已知行为，分数已导出）。
- **bloom=0.5 回归**：opencv 2/2 有效、无 -11（修复前 100% 崩溃）；hybrid 0 发但不崩溃（超出检测能力的 graceful degradation）。
- **环境抽测**（最终构建，1×20 s）：低照度 100 lux 静止 4.5 m：100%/DPS 89.90（无退化）；高噪声 σ=6 旋转 4.5 m：66.7% 命中/DPS 49.70（优于基线旋转）。
- 与 11-26 相比，训练崩溃从"8 次/23 会话"降为"0 次/最终矩阵 8 会话（+bloom/w6/env 共 14 会话 0 崩溃）"。

## 6. 被数据否决/回退的改动（负结果保留）

| 改动 | 结果 | 处置 |
|---|---|---|
| 发布"每结果单发"（W3 arm1） | near DPS 86.92 vs 90.89；消息间隔量化导致发射 −5% | 默认改为 republish（RM_PUBLISH_REPUBLISH=1） |
| mesh_refine_max_iterations=10 | 平移 +4.5 但旋转 −5.9（35 分权重） | 否决，默认 20 |
| hybrid depth_sigma=600 | far 87.45 vs 88.65、trans 82.20 vs 82.73 | 回退 350 |
| W6 2 m fallback 默认开启 | 2 m off/on 均 100%（旧故障未复现，无收益证据） | 保持默认 OFF，作为应急开关 |
| target_filter/history 大改默认行为 | 会改变已标定链路 | 默认值=旧行为，仅接线 + 打印 |

## 7. 遗留问题与风险（需答辩/现场注意）

1. **静止 6 m 方差**：官方矩阵 74.06/90.97（均值 82.51），但专项 4 attempts 最终构建均值 89.54 vs 基线 82.59（见 §4.7a）→ 属会话抽签而非回退；现场 2 次取高规则可缓解。
2. ~~**旋转 QF 环境上限**：面板命中率 62–71%，几何命中 88%+；继续提升需改仿真器物理（违规）或进一步提高模型覆盖率（W5 已 +20pt）。~~
   **2026-11-27 更正**：QF 已定位为仿真器判定 bug 并按要求修复（回放 117/117 恢复，现场 QF 104→0、
   旋转命中率 64.7%/67.5%→91.0%/90.9%）。本报告及此前所有含 QF 的旋转分数只对旧仿真器成立，
   不能与修复后分数混表。详见 [simulator_hit_detection_fix.md](simulator_hit_detection_fix.md)。
3. **hybrid 依赖**：CUDA/torch/ultralytics/仓库外权重；异步化降低延迟但依赖不变；正式计分仍建议 opencv。
4. **display 口径**（C7）：A/B 结果见 §4.7；若采纳 display=false，需同步更新冻结配置与 bench 启动方式。
5. ASAN 构建轮次未做（P0 修复已用 core+回归验证）；建议 CI 定期跑 bloom 回归。
6. P2-9 长缺口维持"不做"：hybrid 重训（无标注管线/权重固定，风险高）、EKF/每板半径（历史数据无收益）、7.5 m 远距（检测物理极限）。

## 8. 证据与复现

- 证据包：**submission/final_acceptance_20261127/**（final_matrix 全量、ab 各臂 summary、analysis、stability/SHA256SUMS）
- 冻结二进制：/tmp/training_final_r1；构建来源 commit 见 git log --oneline -10（分支 round23-fixes）
- 复现：
  - 官方四项：bash scripts/run_final_acceptance_20261127.sh OUT（两模式、per-item 会话）
  - P0 回归：bash experiments/regression_crash_bloom.sh OUT
  - A/B 记录：docs/fix_ab_results_20261127.md（含每臂 2 attempts 原始 DPS/命中）
- 启动参数核对：每次 run 的 training.log 首两行打印生效 target_filter/motion/max_range/coast/rotation_model/mesh 参数。

## 9. 验收结论

- **整改通过（在"不降低 DPS/命中率/稳定性"约束下）**：P0 关闭；最终官方四项 16/16 有效、0 崩溃；opencv 加权 71.73→75.11、hybrid 69.24→75.91，除 opencv 近静止 best 在噪声内 −0.52 外全部提升；延迟、旋转覆盖率、hybrid 尾延迟显著改善；被数据否决的改动均已回退并保留开关。
- **正式计分建议**：opencv 线（无 GPU/权重依赖，四项不劣于 hybrid 且本轮提升幅度明确）；hybrid 用于答辩/自由演示（异步分类后延迟尾部已消除）。
- **现场前仅剩的收尾项**：① 冻结配置哈希与最终二进制归档（证据包 SHA256SUMS）；② 答辩材料引用本报告与证据包；③ display=false 口径留待下一轮（见 §4.7c）。
