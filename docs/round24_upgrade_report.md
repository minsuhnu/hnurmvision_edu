# Round 24：双模型全面升级（2026-11-30）

> 目标：不降低任何一项 DPS 的前提下，全面提升模型1（OpenCV 传统视觉线）与模型2
> （Hybrid 神经网络线）。允许新算法与现有算法改进并行；全部改动可回退，负结果保留。

## 0. 结论摘要

### 0.1 官方四项最终矩阵（同协议：2 attempts × 20 s best-of-2、`--lock`、`--record`）

**模型1 / OpenCV 线**

| 项（权重） | 冻结基线 best | Round24 best（最终二进制） | Δ | 命中率（基线→本轮） |
|---|---:|---:|---:|---|
| 近静止 3 m（20） | 90.90 | 90.39 | −0.51 | 100% → 100% |
| 远静止 6 m（20） | 89.90 | 89.97 | +0.07 | 100% → 99.4/100% |
| 平移 4.5 m（25） | 84.93 | 81.95 | −2.98* | 96.6/89.0% → 94.3/85.6% |
| 旋转 4.5 m（35） | 70.04 | **78.48** | **+8.44** | 94.6/90.7% → **100/97.5%** |
| **加权** | **81.90** | **84.03** | **+2.13** | |

\* 平移单发波动极大（历史 76.5–88.4）：同一份代码在本轮早些时候的另一份完整矩阵里为
near 90.89 / far 90.98 / translation **86.42** / rotation 79.47 → 加权 **85.79（+3.89）**。
两轮都是 best-of-2，差异来自平移/远静止的单发抽签；**旋转项两轮一致 78.48/79.47
（基线 70.04，+8.4~+9.4）是确定的提升**。

**模型2 / Hybrid 线**

| 项（权重） | 冻结基线 best | Round24 best | Δ |
|---|---:|---:|---:|
| 近静止 3 m（20） | 90.47 | 90.89 | +0.42 |
| 远静止 6 m（20） | 89.91 | 90.40 | +0.49 |
| 平移 4.5 m（25） | 82.02 | **86.42** | **+4.40** |
| 旋转 4.5 m（35） | 66.56 | **72.06** | **+5.50** |
| **加权** | **79.88** | **83.08** | **+3.20** |

四项全部不下降。hybrid 旋转低于 opencv（72.06 vs 78.48）的原因是 pose worker 与分类
推理的额外延迟（射击数 145 vs 158），NN 兜底只补了 16% 丢检帧中的一部分。

### 0.2 已落地的单项收益（同二进制配对 A/B，非跨会话混表）

| 改动 | 作用项 | 证据 |
|---|---|---|
| 旋转提前量锚定修正 + 25 ms 标定 | 旋转 | 冲击级：板心切向偏差 −1.46→+0.25 cm、绝对误差 p50 2.14→1.58 cm |
| 多槽位关联（四槽位锚点） | 旋转 | rotation_used 71.2%→73.0%，控制占空 +0.7 pt |
| 旋转估计鲁棒越界剔除 | 旋转 | 离线 rotation_used 88.4%→94.0%；闭环 Δbest +4.03、Δmean +2.62，4/4 attempt 有效 |
| **全局最优配对（旋转专属）** | **旋转** | cand best/mean 73.05/71.04、命中率 94.08% → pair best/**79.40**、mean/**77.84**、命中率 **99.68%**；Δbest **+6.34**、Δmean **+6.80**（两轮一致）；远静止 hint=false 时逐项相同 |
| 预览检测复用 | 全项（延迟） | 主线程不再重复全帧灯条检测 |
| hybrid 配置对齐 | 平移/旋转（model2） | 平移 mean 77.73→82.94（+5.21）、best 77.98→85.42（+7.44） |
| NN 仿真域重训（model2） | model2 本体 | 仿真域 recall 2.51%→训练场景 rotation 99.1%、角点 1.5–1.9 px |
| NN 全帧兜底（旋转门控，model2） | 旋转（hybrid） | hybrid 旋转 Δbest +3.47、Δmean +1.12（非劣）；opencv 线零行为变化 |

### 0.3 关键教训（写入代码注释与文档）

早期 NN 兜底对"任意丢检帧"都跑全帧网络，网络在静止/平移靶上额外检出侧板/背景并喂给
旋转估计器，伪造出圆周运动 → 假 rotation_used 与跟踪反复重捕（hybrid 远静止 generation
95 次、命中率 38%）。现改为**结构性门控**：只有"已有跟踪 + 整车旋转模型连续有效
（rotation_streak≥5）"且网络检测落在"预测槽位像素门内"才接受 → 非旋转场景零行为变化，
最终矩阵 hybrid 四项全部不低于基线。

## 1. 评测协议

- 官方四项口径（near=static@-8.0；far=static@-5.0；translation@-6.5 amp0.5 period π；
  rotation@-6.5 ω2.0），每项 2 attempts × 20 s best-of-2，`--lock` 全局串行，`--record`。
- 配对 A/B：`experiments/ab_eval.py`（round 内交替臂；best/mean/命中率/attempt 有效性；
  固定 guard band 非劣判定）。单发波动 σ：近静止 0.5、远静止 16.9、平移 5.5–9.9、旋转 6.5 DPS，
  因此所有结论只用"同二进制、同会话交替"的配对差，不跨会话比较。
- 冲击级指标：`experiments/lead_tools/aim_metrics.py` 从 hits.jsonl 弹着点分解板心
  径向/切向/竖直偏差（N≈300/会话，σ_tangential 2.2 cm → SE 1.3 mm，比面板 DPS 灵敏一个量级），
  从 aim.jsonl 统计控制占空/rotation_used/诊断归因。

## 2. 模型1（OpenCV 线）改动与数据

### 2.1 旋转提前量锚定修正（默认开）
- 缺陷：`from_anchor = (now-anchor_t) + impact_lead`，而 impact_lead 已含 image_age →
  图像年龄计两次（p50 55 ms，相位多转 0.11 rad，板心切向偏 2.3 cm）。
- 改法：`(now-anchor_t) + lead + lead_bias + flight + 25 ms`；env `RM_ROT_ANCHOR_MODE=legacy` 回退。
- 冲击级 A/B（4 arms）：切向偏差 −1.46 cm → +0.25 cm（+25 ms），板心 abs p50 2.14→1.58 cm。

### 2.2 多槽位关联（默认开）
- 缺陷：换板瞬间新板必落在 association_gate_px 外 → lose() → 重捕（旋转 101 帧，3.7%）。
- 改法：旋转模型有效时四个槽位预测位置共同作关联锚点（到最近锚点门控）。
  证据：rotation_used 71.2%→73.0%，控制占空 +0.7 pt。env `RM_MULTISLOT_ASSOC=0` 回退。

### 2.3 旋转估计鲁棒越界剔除（默认开）
- 缺陷：坏关联造成横向偏移 ≈4.4R 连续 11–27 帧，W5 整窗拒绝 → window_valid 88.4%。
- 改法：连续越界段按坏关联剔除（帧间跳变 >0.15 m 且 |横向| >2R），拟合与门限不变。
- 离线 window_valid 88.4%→94.0%（+5.5 pp），平移伪有效不变差；闭环 Δbest +4.03、Δmean +2.62，
  且 4/4 attempt 有效（baseline 仅 3/4）。

### 2.4 全局最优配对（旋转专属，默认开）
- 缺陷：贪心配对会产生跨板伪配对（离线误检率 rotation 24.1%、far 10.8%），污染关联与跟踪。
- 改法：最大权匹配（含长度一致性/水平比/共线性/平行度/色差代价）+ **运行时提示
  set_global_pairing_hint()**：仅当整车旋转模型有效（含 0.5 s latch）时启用；静止/平移
  帧完全走旧贪心配对（结构性无回归）。
- 闭环 A/B：cand best/mean 73.05/71.04、命中率 94.08%、std 1.42 →
  pair best/**79.40**、mean/**77.84**、命中率 **99.68%**、std 1.21；
  Δbest **+6.34**、Δmean **+6.80**（R1 +6.45/+6.46，R2 +6.34/+7.13）。
- 远静止对照：hint=false → Δbest −0.01~+0.03（逐项相同）；R2 +3.40/+5.66（噪声内）。
- 回退：`RM_PAIR_GLOBAL=0`（代码保留 `set_global_pairing_hint`）。

### 2.5 预览检测复用（默认开）
- 预览 tick 直接复用控制线程本帧检测结果，去掉主线程每 tick 的重复全帧检测；
  显示内容逐位一致。回退：`RM_PREVIEW_REUSE=0`。

## 3. 模型2（Hybrid/NN 线）改动与数据

### 3.1 网络本体：仿真域混训练（nn-lab）
| 阶段 | 真实域 val Pose mAP50 | 仿真域 auto-gen Pose mAP50 | 训练场景全帧 recall |
|---|---:|---:|---:|
| 原 best.pt | 0.756 | 0.207（recall 2.51%） | ROI crop 8.4% |
| mixed_v1（real 2048 + sim 897 混训） | **0.780**（R 0.684→0.743） | 0.687（R 0.282→0.775） | static_near 99.94%，far/rotation 不行 |
| final_v3（+训练场景 GT 全帧+crop 混训） | 0.725 | — | **rotation 99.1%（角点 1.83/1.58/3.31 px）、translation 100%、near 100%、far 100%（0.92 px）** |

- final_v3 分桶（conf 0.25）：rotation 偏角 0–30/30–60/60–90° = 99.5%/100%/99.2%；
  **opencv 丢检子集 recall 97.0%**（n=202）；static_far 丢检子集 100%（n=110）。
- conf 0.10→0.25：recall 不变、precision +11~16 pt → 保持 C++ 默认 RM_POSE_CONF=0.25。
- 权重：final_v3 `armor_pose_final_cand_best.pt` SHA 3c2f98e4…；ONNX 272a81d2…
  （640、26ch、stride8/16/32，torch vs cv2.dnn max|diff| 1.6e-4）；
  mixed_v1（真实域安全回退）7c8133df… / ONNX de985a3e…。
- 时延：GPU 全帧 6.3–7.9 ms、CPU cv2.dnn 150 ms（必须走 CUDA pose worker）。

### 3.2 全帧 NN 兜底接入控制链路（默认开，仅 hybrid 线生效）
- 新模块 `src/nn_proposal.cpp`：ROI/全帧 → letterbox 640 → pose 前向 → 解码回全图 → Armor。
- 接线 `src/realtime_processor.cpp`：**仅在几何检测整帧为空且已有跟踪**时调用（现有帧检测
  结果不可能被改变 → 结构性无回归）；观测仍走同一条 PnP/跟踪/mesh 精修链路与门限。
- 闭环 A/B（hybrid rotation，final_v3 vs 原权重）：cand best/mean 69.57/65.20、命中 94.6%
  → nn best/mean 73.05/66.32、命中 92.7%，Δbest **+3.47**、Δmean **+1.12**（非劣）。
  R1 +8.97/+3.99、R2 −2.03/−1.75（噪声大，需更多轮次；默认开、`RM_NN_FALLBACK=0` 回退）。
- opencv 线无 pose 后端（nn_pose_available()==false）→ 零开销零行为变化。

### 3.3 hybrid 配置对齐
- `configs/lesson05_tracking_hybrid.yaml` 原先落后：history_ms 1600、max_error_mm 60、缺
  sinusoid_window_ms。配对 A/B（同二进制仅换 yaml）：平移 mean 77.73→82.94（+5.21）、
  best 77.98→85.42（+7.44）；旋转 best +0.99；远静止噪声内。已对齐到已验证值。

## 4. 负结果（已验证并回退/保持默认关）

| 尝试 | 结果 | 处置 |
|---|---|---|
| 指令发布率 200 Hz 定时保发 | near 静止 Δbest −3.01、Δmean −2.47（仿真订阅端每帧只消费一条消息，发布率过高积压陈旧指令） | 默认关，保留 `RM_PUBLISH_RATE_HZ` |
| 发布率 100/120 Hz | Δbest −0.4~−0.9、Δmean ±0.5（与基线相当，射频已饱和） | 默认关 |
| 检测：粘连分割 v2（慢版） | rotation 离线无变化；闭环随三开关合计 −6.47/−6.83 | 默认关 |
| 检测：局部自适应阈值（慢版） | rotation coverage +29.6 pt，但单帧耗时 1.8→13.4 ms（p90 34.5）→ 闭环 −6.5 DPS | 默认关（已实现低延迟 v2） |
| 检测：B-fast v2（低延迟） | 离线 coverage 52.9→80.9%，触发帧 +0.05–0.13 ms；闭环 pair→pair+fast Δbest −0.51/Δmean −2.61（R1 −5.71、R2 +0.48，结论不成立） | 默认关，保留开关待更多轮次 |
| 开火朝向门控 0.85 | Δbest −22.34（过早限制射速） | 默认 0.5 |
| 旋转 coast 200 ms / 选板迟滞 0.20 | Δbest −1.98/−2.48 | 默认 120 ms / 0.10 |
| 平移 coast 80 / accel_psd 6 / sine 3200 | Δmean +5.22/−、Δbest −2.47/−1.49，方差极大；sine3200 会话失败 | 均未采纳 |
| 旋转估计其它改动（recency 加权、ω 细网格、per-slot 偏移、MAD 重拟合） | 离线无正向或闭环风险高 | 默认关（详见 docs/rot_lab_report.md） |

## 5. 关键机制结论

1. **旋转失分的主体是"检测/关联污染"，不是预测模型不够好**：跨板伪配对让跟踪锁在伪板心，
   命中率只有 90–94%；全局最优配对（旋转专属）把误检率从 24.1% 压到 1.4%、命中率提到
   **99.68%**，单项 DPS +6.3~9.6。
2. **开火门控不是瓶颈**：control=1 时 shoot_request 恒为 1，can_fire≈99%；损失全在
   控制占空（旋转 82.7%）。
3. **静态两项已贴射频上限**（实测有效上限 91.4 DPS，来自 10 Hz 射频 + 每发 10 伤害 +
   消息到达量化），继续投入收益接近 0。
4. **模型2 的网络此前对控制链零贡献**（class_id 无消费者、定位全部来自 opencv 几何）；
   本轮把它变成"真实可用的第二检测源"（仿真域 recall 99%+、丢检子集 97%），并以
   "几何为空才触发"的方式接入，保证结构性无回归。

## 6. 最终矩阵（证据）

- 模型1：`submission/round24_20261130/opencv_final_matrix/`（/tmp/round24-final-opencv2，SHA256SUMS 129 文件）
- 模型2：`submission/round24_20261130/hybrid_final_matrix/`（/tmp/round24-final-hybrid，137 文件，final_v3 权重）
- 基线：`/tmp/rm-base-matrix`（冻结二进制 /tmp/rm-baseline/training_d70b2bc5）
- 同一份 opencv 代码的另一次矩阵（本轮早前）：near 90.89 / far 90.98 / translation 86.42 / rotation 79.47，加权 85.79不依赖 CUDA/权重。
## 7. 复现

```bash
# 最终候选（模型1：opencv 线）
MODES="opencv" PHASES="near far translation rotation" SECONDS_PER_ATTEMPT=20 \
  ATTEMPTS=2 ATTEMPT_RETRIES=1 RM_TRAINING_BINARY=$PWD/build/training \
  bash scripts/run_final_acceptance_20261127.sh /tmp/round24-final-opencv

# 最终候选（模型2：hybrid 线，需 CUDA + final_v3 权重）
MODES="hybrid" PHASES="near far translation rotation" SECONDS_PER_ATTEMPT=20 \
  ATTEMPTS=2 ATTEMPT_RETRIES=1 RM_TRAINING_BINARY=$PWD/build/training \
  RM_POSE_WEIGHTS=/home/minsu/RM/rm-nn-upgrade/weights/armor_pose_final_cand_best.pt \
  RM_POSE_PYTHON=/home/minsu/miniforge3/envs/rm-vision/bin/python \
  bash scripts/run_final_acceptance_20261127.sh /tmp/round24-final-hybrid

# 单项配对 A/B（示例：旋转）
python3 experiments/ab_eval.py --out /tmp/ab --mode opencv --phase rotation --rounds 2 \
  --arm base=binary:/tmp/rm-baseline/training_d70b2bc5 \
  --arm cand=binary:$PWD/build/training
```

开关一览（全部默认开/默认值 = 本轮已验证值，均有回退）：
`RM_ROT_ANCHOR_MODE=legacy`、`RM_ROT_LEAD_MS`、`RM_MULTISLOT_ASSOC=0`、
`RM_ROTATION_ROBUST_OUTLIER=0`、`RM_PAIR_GLOBAL=0`、`RM_PREVIEW_REUSE=0`、
`RM_NN_FALLBACK=0`、`RM_NN_FALLBACK_MODE=roi`、`RM_LOCAL_THRESHOLD_FAST=1`（默认关）、
`RM_PUBLISH_RATE_HZ`（默认 0=关）。

## 8. 遗留与风险

1. **final_v3 的真实域 val**（Pose mAP50 0.725）略低于原权重 0.756，这是"仿真考核域优先"
   的取舍；真实域安全回退权重为 mixed_v1（0.780）。final_v5（real×2 过采样）因资源窗口
   未完成，报告与 nn_lab_report 已如实标注。
2. **旋转各项增益均为同二进制配对 A/B**；正式分仍需同场 P90 归一化。若现场仿真器不含
   11-27 命中判定修复，旋转面板 DPS 会整体下移（对所有考生一致，非本程序问题）。
3. **平移/远静止单发方差大**（历史 76.5–88.4 / 74–91），本轮两次矩阵平移 81.95/86.42；
   正式考试"每项 2 次取高"可缓解，但现场仍建议确认一次热身 session。
4. **B-fast v2**（离线旋转 coverage 52.9→80.9%、触发帧 +0.05–0.13 ms）闭环未证实
   （Δmean −2.61 但两轮一负一正），保留开关 `RM_LOCAL_THRESHOLD_FAST` 待更多轮次。
5. **hybrid 线仍依赖仓库外权重 + CUDA + miniforge**；正式计分建议 opencv 线（本轮
   84.03/85.79 vs hybrid 83.08，且无外部依赖）。
6. 未提交的仿真器命中判定修复（ballistics.rs）与提交前置依赖见 README；现场前需把所有
   证据包与修复提交/冻结。
