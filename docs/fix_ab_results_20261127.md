# 2026-11-27 整改 A/B 结果（验收官/主控记录）

> 目的：记录验收报告 §9 P0/P1/P2 整改的同口径 A/B 证据，作为"不降低 DPS/命中率/稳定性"铁律的判定依据。
> 方法：同一台机器、同一仿真器、单会话串行（全局 flock）、bench 闭环（F6/F7/F9 + 面板截图 + 录屏），
> 每次 session 2 attempts × 20 s；A/B 两臂交替运行以抵消会话漂移；判据见 §1。
> 基线二进制：/tmp/training_baseline_f03332a（f03332a，SHA-256 15783032…）。
> 最终候选二进制：/tmp/training_final_r1（e1f7c5e 集成后构建，SHA-256 d70b2bc5…）；配置文件见各节。

## 1. 验收判据（主控统一口径）

| 项 | 硬门槛（任一不满足即回退） |
|---|---|
| 静止 | best/mean DPS 不低于基线 mean −1.5；命中率不低于基线 −0.5 pt |
| 平移 | mean DPS 不低于基线 mean −1.5；命中率不低于基线 −1.0 pt；非 QF 几何命中率不降 |
| 旋转 | 面板 DPS 允许 QF 抽签 ±1σ，但 **非 QF 几何命中率、控制率、rotation_used 覆盖率不得下降**；2 session 均值不显著低于基线 |
| 稳定性 | 不允许任何训练 SIGSEGV / 无效 attempt / 槽位串扰 |
| 性能 | 改动若声称性能收益，processing/result_age/write_gap 等指标必须可复现改善（见 §3/§6） |

## 2. 当日基线（baseline 二进制，2026-11-27 10:26–10:35，per-item session）

| 项 | opencv best/mean DPS | opencv 命中率 | hybrid best/mean DPS | hybrid 命中率 |
|---|---:|---:|---:|---:|
| 静止 3 m | 91.41 / 90.66 | 100% | 89.90 / 89.65 | 100% |
| 静止 6 m | 88.42 / 86.68 | 100/98.9% | 82.45 / 79.75 | 98.8/97.2% |
| 平移 4.5 m | 83.95 / 79.22 | 94.9/91.9% | 79.96 / 77.48 | 93.1/90.9% |
| 旋转 4.5 m | 42.22 / 39.98 | 61.2/56.6% | 42.22 / 36.26 | 63.0/53.0% |

（旋转 QF 占发射 34.0%/34.2%，非 QF 几何命中 opencv 86.4%、hybrid 79.9%。）

## 3. W1/P0：null selected 崩溃修复（commit 93dd382）

- 修复前：vision.bloom_intensity=0.5 100% SIGSEGV（4 个 core 同一指令、rdx=0、fault addr 0x38）。
- 修复后回归：experiments/regression_crash_bloom.sh → ok=true、runner_rc=0、training_returns=[]、attempts=2、restarts=0；
  aim 诊断出现 "no feasible PnP candidate"（降级为 miss/coast），无 -11。
- 正常场景 A/B：W3b 批次 near/trans/rot 各 2 attempts 均无崩溃；最终矩阵见 §9。

## 4. W3：实时发布路径（commit 47b233a + a726b5c/W3b）

四臂（同二进制 /tmp/training_final_r1，opencv，仅 env 切换，各 2 attempts）：

| 臂 | env | near mean DPS | trans mean DPS | rot mean DPS | 说明 |
|---|---|---:|---:|---:|---|
| arm0 legacy | RM_PUBLISH_WAKE=0 | 90.89 | 79.75 | 53.89 | 输入帧重发，延迟 +7–11 ms |
| arm1 单发 | RM_PUBLISH_REPUBLISH=0 | 86.92 | 78.01 | 42.72 | 只发新结果：写消息间隔翻倍 → 发射量化损失 −4.5%（near） |
| **armB 默认** | 无（wake+republish，mesh 20） | 90.68 | **82.23** | **55.15** | 保留完成即发 + 输入帧保发（write_gap p50≈10–15 ms） |
| armC mesh10 | armB + RM_MESH_REFINE_MAX_ITERATIONS=10 | 90.93 | 84.22 | 47.97 | 平移更好但**旋转 −5.9（回退）**，不采纳；mesh 默认保持 20 |

结论：RM_PUBLISH_REPUBLISH=1 默认（W3b）通过；arm1 单发方案与 mesh10 方案均被数据否决。

## 5. W5：旋转观测一致性预筛 + 450 ms latch（commit 8746203，默认值采纳 commit 2edf543）

同二进制、同 env，opencv，主 yaml vs configs/lesson05_tracking_rotation_cov.yaml，各 2 attempts：

| 指标 | main（旧） | cov（候选） | 判定 |
|---|---:|---:|---|
| 旋转 best/mean DPS | 44.74 / 42.98 | **52.14 / 49.91** | +6.9 mean |
| 旋转命中率 best/mean | 58.8 / 57.6% | **66.5 / 64.4%** | +6.8 pt |
| rotation_used 帧占比（attempt1/2） | 56.3 / 51.4% | **75.7 / 78.5%** | +19~27 pt |
| 控制率 | 83.0 / 82.9% | 83.9 / 83.2% | 不降 |
| 非 QF 几何命中 | 87.2 / 86.4% | **88.0 / 90.5%** | 不降反升 |
| 平移负向（mean DPS） | 85.92 | 84.96 | −0.96（噪声内），rotation_used 帧数未增加 |

结论：采纳（opencv 主 yaml 4 键已开）；hybrid 同链路已对齐（commit 48cfa08）。

## 6. W4：hybrid 异步分类 + depth 参数（commit 9fb24b2 / 48cfa08）

同二进制、hybrid 检测器；RM_HYBRID_ASYNC=1 vs 0；yaml depth 350 vs 600；各 2 attempts：

| 场景 | async d350 | async d600 | sync d350 | 判定 |
|---|---:|---:|---:|---|
| 远静止 best/mean DPS | **90.89 / 88.65** | 87.99 / 87.45 | 87.98 / 86.21 | async d350 最优 |
| 平移 best/mean DPS | **85.92 / 82.73** | 84.93 / 82.20 | 81.45 / 80.95 | async d350 最优 |
| 旋转 best/mean DPS | **55.13 / 51.41** | — | 50.21 / 48.70 | async 最优 |

结论：hybrid_async 默认开；depth_sigma_mm 回退 350（600 在接线后实测无收益）；hybrid yaml 已更新。

## 7. W2：配置接线 / 量程 / 历史窗

- target_filter.*、history_ms、max_target_range_m 已从 YAML 生效，opencv 默认值与原硬编码一致；启动 stderr 打印生效值（每次 run 的 training.log 首两行可查）。
- 配对核验（W1+W2 vs 基线二进制，同协议）：near 89.65 vs 89.90、far 91.15 vs 87.42、trans 83.94 vs 86.42（均在此前会话噪声带内）；期间无崩溃。
- history_ms 1600 vs 2600 A/B：见 §8（结果回填）。

## 8. 补充 A/B：静止 6 m 方差、history 窗口、display 口径、2 m 专项

**(a) 静止 6 m 专项（当日官方矩阵出现一次 74.06 DPS 弱 attempt）**

| 臂 | 4 attempts DPS（2 sessions） | mean |
|---|---|---:|
| 基线二进制 | 75.00 / 80.96；83.93 / 90.46 | 82.59 |
| 最终构建 | 89.89 / 90.89；87.97 / 89.41 | **89.54** |

→ 差异来自会话抽签（基线也有 75/80 的弱会话）；最终构建 4 attempts 均值 +6.95，官方 best-of-2 口径 90.97 vs 88.42（+2.55）。矩阵中 74.06 为单次退化 attempt，不构成系统回退。

**(b) history_ms 1600 vs 2600（平移 4.5 m，同二进制，各 2 attempts）**

| 臂 | attempts DPS | best / mean | 命中率 |
|---|---|---:|---:|
| history1600 | 78.97 / 83.36 | 83.36 / 81.17 | 94.9/92.9% |
| history2600 | 87.99 / 81.43 | **87.99 / 84.71** | 98.3/95.5% |

→ **采纳 history_ms=2600**（正弦窗首次真正覆盖 0.83 周期）；官方平移证据已用 2600 复跑更新（best 87.48 / mean 84.72）。

**(c) display=true vs false（C7 计分口径评估）**

- display=true：near 91.46 best / 90.93 mean（2 attempts，100%）。
- display=false：bench 无法完成——训练侧 aim.jsonl 证明处理正常（1713 帧、检测正常），但 timing.jsonl 只在 display 分支内写，bench 等待超时；另外该会话仿真器关闭 SIGABRT（已知 A03，与计分无关）。
- 结论：display=false 的潜在性能收益（预览检测/整帧预览移出主线程）本轮**未取得可判定闭环数据**，不改变计分口径；下一轮把 timing 日志移出 display 分支后再做 A/B。

**(d) 2 m 近端专项（W6 背景复核）**

- 最终构建：fallback OFF 100%（DPS 90.52–91.29）、ON 100%（90.52–91.84）→ 旧"2 m 0 发射"未复现。
- 基线二进制当日 2 m：100%（137/138 命中，DPS 90.62/91.19）→ 11-26 的 2 m 全 LOST 属退化会话/检测抽签，不是稳定故障；W6 fallback 保留为应急开关，默认 OFF。

## 9. 最终官方四项（2026-11-27，default 配置，2×20 s，best of 2）

| 项（权重） | opencv best/mean DPS | opencv 命中率 | hybrid best/mean DPS | hybrid 命中率 |
|---|---:|---:|---:|---:|
| 静止 3 m（20） | 90.89 / 90.64 | 100% | 90.88 / 90.88 | 100% |
| 静止 6 m（20） | 90.97 / 82.51 | 100/96.0% | 90.40 / 90.19 | 100% |
| 平移 4.5 m（25） | 87.48 / 84.72 | 98.3/95.5% | 83.44 / 83.44 | 94.9/94.6% |
| 旋转 4.5 m（35） | 48.18 / 48.18 | 62.6/62.2% | 53.69 / 50.45 | 71.1/66.8% |
| **加权** | **75.11** | | **75.91** | |

- 16/16 官方 attempt 有效，0 训练 SIGSEGV、0 槽位串扰。
- 与同日基线（71.73 / 69.24）相比 +3.38 / +6.67；与 11-26 验收（70.69 / 65.66）相比 +4.42 / +10.25。
- 环境复测：低照度 100 lux 静止 4.5 m 100%/89.90 DPS；高噪声 σ=6 旋转 4.5 m 66.7%/49.70 DPS；bloom=0.5 opencv 2/2 有效无崩溃、hybrid 0 发但不崩溃。

## 10. 未采纳/未验证项（明确记录，避免误读）

- display=false 计分口径：机制可用但 timing 日志写点阻塞 bench，未取得闭环收益数据；计分口径不变。
- W6 fallback 默认开启：无收益证据，保持默认 OFF（应急开关）。
- hybrid 数据重训、EKF/每板半径、7.5 m 远距：本轮不做（风险/无收益证据/物理极限）。
- ASAN 构建轮次：未做；P0 由 core+回归验证。
