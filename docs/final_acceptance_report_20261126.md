# 双策略自瞄模型验收考核报告（2026-11-26 现场复测）

- **验收对象**：/home/minsu/RM/hnurmvision_edu，分支 round12-delivery，HEAD f03332a（2026-11-26 20:33 +08:00）
- **交付二进制**：build/training，SHA-256 157830322f8d268000d01e33ce1dd4e081ab59e8b4e8725810f0f8411b7f97d1（20:23 构建）
- **配置**：opencv 线 configs/lesson05_tracking.yaml（255e4515…）、hybrid 线 configs/lesson05_tracking_hybrid.yaml（34ffa681…）、仿真 configs/simulation.yaml（5f206289…）
- **仿真器**：Daedalus 教学仿真，release 二进制 576ab07b…；X11 真实窗口 + bench.py 闭环（F6 选靶 / F7 计分 / F9 导出 / 面板截图 / X11 录屏 / GT 遥测）
- **复测时间**：2026-11-26 20:38–21:12（Asia/Shanghai），全程单会话串行（全局 flock），未修改交付二进制与配置
- **验收官结论**：**有条件通过（需整改）**。四项功能与量化水平达标且相对历史基线显著提升；但存在 1 个已定位到源码行的 P0 崩溃缺陷、若干配置/证据一致性缺陷，以及旋转靶 QF 环境上限与 hybrid 线尾延迟问题，见 §7–§9。

---

## 1. 30 秒结论

1. **量化能力（本轮实测）**：opencv 线四项 best DPS = 90.40 / 89.97 / 81.45 / 40.72（加权 70.69）；hybrid 线 = 89.40 / 77.98 / 77.98 / 36.25（加权 65.66）。近/远静止命中率均为 100%（opencv），平移 best 93.7%，旋转 best 58.2%。
2. **旋转项不是"瞄不准"**：面板 58.2%，其中 QueryFailure（仿真器 swept 查询失败、整发不计伤害）占发射 26.2%–36.5%；旋转模型生效时非 QF 几何命中率 95%–100%，模型未生效时降到 61%–71%。面板命中率已接近 63%–71% 的环境上限。
3. **双策略本质是"同一控制链路的两种检测前端"**：hybrid 只在 opencv 几何候选上追加神经网络编号分类，且编号/置信度在控制链路无消费者（审计证据），代价是 +8.4 ms/次、最多 3 次/帧的推理与更长的尾延迟。本轮 hybrid 远静止 best 77.98 DPS（opencv 89.97），主因是 result_age>150 ms 触发 fail-closed 的帧达 98 个（opencv 0 个）、射速 7.85 Hz vs 8.99 Hz，另有 11 发俯仰方向弹着偏差。
4. **P0 缺陷（本轮最重要发现）**：训练进程在 src/lesson04_runtime.cpp:770 对空指针 selected 解引用导致 SIGSEGV。本轮 8 次崩溃（5 个会话），4 个 core 故障点完全一致；vision.bloom_intensity=0.5 可 100% 复现。已用独立 debug 构建验证修复（加空指针检查后不再崩溃，降级为"无可行的 PnP 候选"）。**交付二进制仍未修复。**
5. **距离包线**：有效区间约 2.5–6 m。2 m 时 mesh 精修全部拒绝、全程 LOST、0 发射；7.5 m 时 opencv 训练崩溃、hybrid 仅 7 发 0 中。"max_target_range_m=8.0" 在当前二进制中未接线，不能作为能力依据。

![官方四项对比（上：opencv；下：hybrid）](../submission/final_acceptance_20261126/demo/montage_official.png)

---

## 2. 验收设置与测试协议

### 2.1 考核规则（《总结与考核》）

- 基本功能 4 项：静止近、静止远、平移中、旋转中；同一运动状态由近到远；每项测 2 次取较高。
- 单项 DPS = 有效命中伤害总量 ÷ 统计时长；权重 20/20/25/35（合计 100）。
- 单项归一化 s_i = min(DPS_i / DPS_ref,i, 1)，DPS_ref,i = 同场全体考生该项 DPS 的 90% 分位；总分 = Σ w_i·s_i。
- 测试期间不得手动干预云台/开火/参数；程序崩溃/失去响应时测试继续，可重启后使用第二次机会。

### 2.2 本地复测口径（与 experiments/run_assessment.sh 一致）

| 项 | 距离 | 运动 | 设置 |
|---|---|---|---|
| 静止近 | 3.0 m（training.targets_x=-8.0） | 静止 | 20 s × 2 attempts |
| 静止远 | 6.0 m（targets_x=-5.0） | 静止 | 20 s × 2 |
| 平移中 | 4.5 m（targets_x=-6.5） | z 正弦 A=0.5 m、周期 π（峰值 1.0 m/s） | 20 s × 2 |
| 旋转中 | 4.5 m | 2.0 rad/s | 20 s × 2 |

- 计分窗口：F7 开始/停止；分数以仿真器面板 F9 导出为准；每 attempt 自动抓面板 PNG、录 20 fps X11 视频、记录 GT 与 aim/hits/timing/io 日志。
- 槽位校验：hits.jsonl 的 launch.selected 与窗口槽位一一核对，杜绝 F6 失效导致的"假旋转 99%"。
- 本报告只采用 status=ok 且 test_seconds≈20 s 的干净 attempt；首轮"混场"会话（translation+rotation 同会话）出现训练崩溃后，按考核允许的重启/第二次机会改为单项会话重跑，矩阵取自重跑会话的 2 次有效成绩。
- 说明：现场距离/速度/参考 DPS 由考核当天统一设定；本地 3/4.5/6 m 与 1 m/s、2 rad/s 仅为演练值，正式分需同场 P90 计算。

### 2.3 两条策略

| 维度 | opencv 线（A） | hybrid 线（B） |
|---|---|---|
| 检测前端 | B−R/R−B 差分 → 阈值 → 轮廓 → minAreaRect → 灯条配对（纯几何） | 同一套 opencv 几何候选 + 神经网络 640 letterbox 位姿推理（每帧预算 3 次，单次约 8.4 ms） |
| 控制后端 | 完全共享：PnP/IPPE、网格可观测精修、卡尔曼滤波、运动模型库、整车旋转模型、选板、弹道/火控 | 同左 |
| 运行时依赖 | ROS 2 Humble / OpenCV / Eigen / yaml-cpp / 仿真器 | 额外：CUDA GPU、torch+ultralytics Python 环境、第三讲权重 best.pt（均在仓库外同级目录） |
| 默认入口 | scripts/run_realtime.sh 默认 opencv | 需显式 --mode hybrid；且默认不会自动使用 hybrid 专用 yaml |
| 考核建议 | **正式计分用 A 线** | 答辩/自由演示（编号稳定性、光照硬例） |

---

## 3. 官方四项量化结果（本轮实测）

### 3.1 主表（2 attempts × 20 s，best of 2）

| 考核项（权重） | opencv best/mean DPS | opencv 命中率 best/mean | opencv 发射数 | hybrid best/mean DPS | hybrid 命中率 best/mean | hybrid 发射数 |
|---|---:|---:|---:|---:|---:|---:|
| 静止 3 m（20） | **90.40** / 89.44 | **100.0%** / 100.0% | 182 / 178 | **89.40** / 88.41 | **100.0%** / 100.0% | 180 / 176 |
| 静止 6 m（20） | **89.97** / 89.72 | **100.0%** / 100.0% | 181 / 180 | **77.98** / 71.52 | **99.4%** / 95.8% | 158 / 142 |
| 平移 4.5 m（25） | **81.45** / 80.46 | **93.7%** / 91.8% | 175 / 178 | **77.98** / 72.51 | **92.9%** / 87.1% | 169 / 166 |
| 旋转 4.5 m（35） | **40.72** / 38.49 | **58.2%** / 55.5% | 141 / 138 | **36.25** / 35.26 | **56.2%** / 54.4% | 130 / 131 |

- 加权 DPS（20/20/25/35，按 best 加权平均）：**opencv 70.69，hybrid 65.66**。
- 全部 16 次官方 attempt 均通过槽位校验；无串槽、无计分窗口伪造（详见 evidence/ 与 analysis/*_trace.txt）。

### 3.2 与历史基线对比（同一考核权重口径）

| 版本/会话 | 近静止 | 远静止 | 平移 | 旋转 | 加权 DPS |
|---|---:|---:|---:|---:|---:|
| 2026-11-24 冻结基线 818f0cc7（16 次完整面板） | 90.89 | 90.97 | 44.74 | 21.85 | 55.2（opencv） |
| Round 13 报告基线（多会话 best） | 89.90 | 89.90 | 72.58 | 21.86 | ≈62.2 |
| Round 17 历史最好（多会话 best） | 91.88 | 90.97 | 88.40 | 45.93 | ≈72.9 |
| **本轮 2026-11-26 现场复测（opencv）** | **90.40** | **89.97** | **81.45** | **40.72** | **70.69** |
| **本轮 2026-11-26 现场复测（hybrid）** | **89.40** | 77.98 | 77.98 | 36.25 | **65.66** |

**解读**：本轮 opencv 加权 70.69 略低于历史多会话最好 72.9（差异主要由旋转项 QF 抽签解释：本轮旋转两次 QF 26.2%/36.5%，属偏高会话）；平移 81.45 / 93.7% 处于历史 82–88 区间下沿但命中率正常，远静止 100% 已是历史最好水平。相对 11-24 冻结基线，四项分别 −0.5% / −1.1% / +82% / +86%（DPS）。

### 3.3 量化得分投影（DPS_ref 未知，给三种参考口径）

> 考核日 DPS_ref 为同场全体考生第 90 百分位，本机无法预知；下表用于说明"分数由参考系决定"，不作为正式成绩。

| 参考口径 | opencv 加权得分 /100 | hybrid 加权得分 /100 |
|---|---:|---:|
| 本轮双策略最好（自参照：90.40/89.97/81.45/40.72） | 100.0 | 92.2 |
| 本机历史最好（91.88/90.97/88.40/45.93） | 93.5 | 86.3 |
| 理论/环境上限（100/100/100/66） | 78.0 | 72.2 |

关键推论：若同场考生较强（P90 接近本机历史最好），opencv 线预计 93 分档；若 P90 接近理论可达上限，则约 78 分档。旋转项权重 35，是总分方差的主要来源。

### 3.4 单次 attempt 原始记录（节选，完整见 evidence/*/ 与 analysis/metrics.json）

| run | attempt | DPS | 命中率 | 发射 | 备注 |
|---|---|---:|---:|---:|---|
| opencv_near | static_1/2 | 90.40 / 88.48 | 100% / 100% | 182 / 178 | 2 发窗口边界 MISS |
| opencv_far | static_1/2 | 89.48 / 89.97 | 100% / 100% | 180 / 181 | 同上 |
| retry_opencv_translation | translation_1/2 | 79.47 / 81.45 | 89.9% / 93.7% | 178 / 175 | Body 13 / 9 |
| retry_opencv_rotation | rotation_1/2 | 40.72 / 36.26 | 58.2% / 52.9% | 141 / 138 | QF 37 / 50 |
| hybrid_far | static_1/2 | 77.98 / 65.06 | 99.4% / 92.3% | 158 / 142 | >150 ms 帧 98 个 |
| retry_hybrid_translation | translation_1/2 | 77.98 / 67.04 | 92.9% / 81.3% | 169 / 166 | Body 12 / 26 |
| retry_hybrid_rotation | rotation_1/2 | 34.27 / 36.25 | 52.7% / 56.2% | 131 / 130 | QF 37 / 44 |

---

## 4. 逐项技术归因

### 4.1 静止近 / 静止远（权重各 20）：已到射频量化上限

- 3 m：182 发 / 20.13 s = **9.04 Hz**，DPS 90.40；6 m：181 发 / 20.13 s = **8.99 Hz**，DPS 89.97。
- 10 Hz 射频 × 10 伤害的理论上限 100 DPS；实际受"仿真器 60 fps 渲染 × 100 ms 冷却"量化限制，9.0–9.1 Hz 即上限，命中率 100%（仅窗口边界 1–2 发记 MISS）。
- 两次 attempt 方差：近 Δ1.92 DPS、远 Δ0.49 DPS，是四项中最稳定的。
- hybrid 近静止与 opencv 等价（100%，89.40 vs 90.40 差异为会话噪声）；**hybrid 远静止退化明显**：best 77.98、mean 71.52，两次 99.4%/92.3%。归因：6 m 处 hybrid result_age p90 125.6 ms、p99 177.6 ms，98 帧 >150 ms 触发 fail-closed；can_fire 仅 0.717（opencv 0.982），射速 7.85/7.06 Hz vs 8.99 Hz；另有 11 发 Body/Environment 弹着（俯仰方向），与网络在 6 m 小目标上的位姿/深度噪声一致。

### 4.2 平移 4.5 m（权重 25）：命中率达标，剩余是重捕瞬态

- opencv：两次 89.9% / 93.7%，DPS 79.47 / 81.45；控制率 98.7% / 97.4%，射速 8.8 / 8.7 Hz；无 QF。
- 未命中构成：Body 13 / 9 发（合计约 9%–6%），Environment 5 / 2 发；来源是重捕/换模型瞬间的俯仰误差（reacquired 5 / 3 次），不是提前量系统偏差（Round 17 已把弹着-速度回归斜率从 0.047 压到 0.006）。
- hybrid：92.9% / 81.3%，DPS 77.98 / 67.04；Body 12 / 26 发（第二 attempt 15.7%），控制率 94.8% / 91.4%，37 帧 >150 ms。hybrid 的平移差距 = 尾延迟 + 深度噪声导致的俯仰误差；其专用 yaml 的 depth_sigma=600 实际未被读取（见 §7.3），所以该差距不能靠现有配置解释或弥补。

### 4.3 旋转 4.5 m（权重 35）：QF 主导，瞄准已接近上限

| 指标 | opencv rotation_1/2 | hybrid rotation_1/2 |
|---|---:|---:|
| 面板命中率 / DPS | 58.2% / 40.72；52.9% / 36.26 | 52.7% / 34.27；56.2% / 36.25 |
| QueryFailure 占发射 | 26.2% / 36.5% | 28.5% / 34.1% |
| 旋转模型生效帧占比 | 46.9% / 48.1% | 42.8% / 55.5% |
| 控制率 / 射速 | 83.6% / 85.0%；7.00 / 6.86 Hz | 79.2% / 78.8%；6.51 / 6.46 Hz |
| 模型生效时非 QF 几何命中 | 96.0% / 95.8% | 95.3% / 约 98% |
| 模型未生效时非 QF 几何命中 | 61.1% / 66.7% | 约 46% / 70.6% |

- 结论一：**旋转项剩下的差距几乎全部来自仿真器 QF**（swept 查询对带角速度物体失败即整发丢弃，不计伤害）。本轮非 QF 几何命中 78%–82%（opencv 两 attempt：81/104、72/88），面板命中率 = 几何命中 × (1−QF)。
- 结论二：**可改进的剩余空间在"模型覆盖率"与"控制连续性"**：模型生效时几乎不脱靶；未生效时命中率减半。若把模型覆盖率从约 48% 提到 80% 且控制率提到 90%，面板命中率理论上可接近 65%–70%（QF 不变），对应 DPS 约 45–50。
- 结论三：开火门控与 DPS 无关（子弹免费、射频固定）；调 fire_tolerance/fire_min_facing 只交换命中率与 DPS，Round 20 已用数据钉死。

### 4.4 双策略对比（答辩口径）

- 两线共享同一 PnP/跟踪/预测/选板/火控链路；hybrid 的神经网络**只做编号分类**，且 class_id/confidence 在控制链路无消费者（lesson04_tracking.cpp:602-605 关联不要求 class_id；main.cpp 只用于预览/日志）。因此"hybrid 精度更高"不成立，它的实测差异全部来自检测几何细节与推理尾延迟。
- 本轮官方四项：hybrid − opencv = 近 −1.00、远 −11.99、平移 −3.47、旋转 −4.47 DPS；hybrid 的 >150 ms 帧（2/98/37/69）与 can_fire 下降（0.986/0.717/0.816/0.601）是主因。
- 因此：**正式计分推荐 opencv 线**；hybrid 保留为答辩/自由演示（网络判数字 + 实测颜色融合的编号稳定性证据）。

---

## 5. 环境与距离鲁棒性演示（非正式计分项）

### 5.1 不同环境（4.5 m 静止 + 4.5 m 旋转，各 1×20 s）

| 环境 | 设置 | opencv 静止 | opencv 旋转 | hybrid 静止 | hybrid 旋转 |
|---|---|---:|---:|---:|---:|
| E0 正常 | 默认（500 lux、噪声 2 DN、无辉光） | 100% / 89.21 | 58.2% / 40.72（正式项 2×20 s） | 100% / 87.97 | 56.2% / 36.25（正式项） |
| E1 低照度 | render.illuminance=100 | **100% / 89.90** | **53.6% / 37.26** | **100% / 88.90** | **56.1% / 34.27** |
| E4 高噪声 | vision.noise_sigma=6.0 | **100% / 89.48** | **56.0% / 39.24** | **100% / 88.89** | **59.2% / 38.24** |
| E3 镜头辉光 | vision.bloom_intensity=0.5 | **训练崩溃（SIGSEGV）** | — | **训练崩溃 ×2** | — |

- **低照度与高噪声无显著退化**（旋转差异在 QF 抽签方差内；静止 100%）。原因：灯条为自发光，低照度主要压暗背景；噪声只加在发布帧，卡尔曼滤波/网格精修吸收了角点噪声。
- **辉光环境是当前能力的硬边界**：不仅 100% 触发 §7.1 的空指针崩溃；即使加空指针保护后，检测也几乎全空（2088 帧仅 24 帧有观测、0 发射）。这说明"强反光/灯条粘连"场景超出当前传统检测门限设计，是自由演示中必须如实说明的局限。
- 阴影（render.shadows=true）本轮未测；仓库历史只做过 observe-only 检出验证（3 m 无退化），不作为性能结论。

![环境矩阵（低照度/高噪声 + 正常）](../submission/final_acceptance_20261126/demo/montage_environments.png)

### 5.2 不同距离（静止靶，1×15 s 或 20 s，标注见下）

| 距离（名义） | targets_x | opencv | hybrid | 结论 |
|---:|---:|---|---|---|
| 2.0 m | -9.0 | **0 发射 / 0 命中**（765/765 帧 LOST，mesh 精修全部拒绝） | **0 发射 / 0 命中** | 近端包线外 |
| 3.0 m | -8.0 | 100% / 90.40（20 s×2） | 100% / 89.40 | 有效 |
| 4.5 m | -6.5 | 100% / 89.21（1×15 s） | 100% / 87.97 | 有效 |
| 6.0 m | -5.0 | 100% / 89.97（20 s×2） | 99.4% / 77.98 | 有效（hybrid 退化） |
| 7.5 m | -3.5 | **训练崩溃（attempt 无效）** | 7 发 / 0 中；控制率 13.8%、观测率 22.1% | 远端包线外 |

- 有效距离区间约 **2.5–6 m**；2 m 失败根因是 mesh 精修在近距离大视角下全部拒绝，7.5 m 失败是检测/位姿退化叠加 §7.1 崩溃。
- 注意：配置声称的 max_target_range_m=8.0 在当前 HEAD 中**没有实现**（load_tracking_state 不读取该字段），不能对外宣称"8 m 上限"。

![距离扫描（2 m 失效 / 3–6 m 有效 / 7.5 m 包线外）](../submission/final_acceptance_20261126/demo/montage_distances.png)

---

## 6. 性能与实时性分析

### 6.1 单帧耗时与丢帧（本轮实测）

| 指标 | opencv（近/远/平移/旋转） | hybrid（近/远/平移/旋转） |
|---|---|---|
| processing p50 / p90 / p99 (ms) | 22.4/30.4/36.6；19.3/21.9/31.6；19.0/21.0/29.6；19.4/29.7/34.2 | 20.9/31.4/39.0；21.1/37.9/92.6；20.3/32.4/80.8；20.1/42.8/84.8 |
| 每 run 被覆盖帧（overwritten） | 559 / 445 / 302 / 346 | 353 / 664 / 664 / 652 |
| result_age p50 / p90 / p99 (ms) | 80.8/99.8/120.8；72.5/86.0/104.1；67.9/82.9/96.4；72.0/92.5/114.6 | 79.8/100.6/125.6；81.9/125.6/177.6；79.9/115.1/158.3；79.3/121.5/167.7 |
| >150 ms 帧数（fail-closed） | 0 / 0 / 0 / 0 | 2 / 98 / 37 / 69 |
| can_fire 帧占比 | 0.991 / 0.982 / 0.902 / 0.649 | 0.986 / 0.717 / 0.816 / 0.601 |
| 有效射速 (发/s) | 9.04 / 8.99 / 8.8 / 7.0 | 8.94 / 7.85 / 8.4 / 6.5 |

- **processing p50 19–22 ms 已超过 60 fps 的 16.7 ms 预算**，主因是 PnP 后网格可观测精修（每个候选跑 LM，300+300 网格顶点 projectPoints，见审计报告 §2.2）；后果是两级队列（ROS keep_last(1) + 处理器单 pending 槽）持续覆盖，每 run 丢 302–664 帧（约 10%–20%）。
- **"解算完成→发布"还有 7–11 ms 未被补偿**：主循环先 read() 等下一帧、再取 latest()，与注释"新结果一到就发指令"不符；对平移提前量是系统性欠给。
- **display=true 的代价**：仓库配置与全部归档证据均为 display=true，主线程在 submit 前额外做整帧灯条检测（2–4 ms）与预览光流；Round 22 的 T3 改动只在 display=false 生效，故在该口径下等于未改。
- hybrid 额外推理（单次 8.4 ms、预算 3 次/帧）把 p99 拉高 2–3 倍，并真实触发 fail-closed；建议把分类彻底异步化或只在缓存未命中时推理。

### 6.2 DPS 上限拆解（解释为什么旋转分数低）

    DPS = 10（单发伤害）× 10（射频 Hz）× 控制率 × 射速利用率 × (1−QF率) × 几何命中率
    静止：100 × 1.00 × 0.90 × 1.00 × 1.00 ≈ 90（实测 90.4，已到上限）
    平移：100 × 0.98 × 0.87 × 1.00 × 0.93 ≈ 79（实测 81.5，略超估计）
    旋转：100 × 0.85 × 0.70 × 0.70 × 0.95 ≈ 40（实测 40.7，其中 QF 占 26–36%）

旋转若要显著提升，只有三条路：降低 QF（需改仿真器物理，违规）、提高模型覆盖率/控制连续性（可行，预计 +5–8 DPS）、或选择更快的射速（受 10 Hz 射频限制）。继续调检测阈值/门控的收益会被 QF 方差淹没。

---

## 7. 稳定性与工程风险（验收重点）

### 7.1 【P0】训练进程 SIGSEGV：已定位到源码行，交付二进制未修复

- 现象：本轮 23 个闭环会话、42 次计分窗口中，训练进程 SIGSEGV（returncode=-11）**8 次，分布于 5 个会话**（opencv_motion 3 次、hybrid_motion 1 次、env_bloom_opencv 1 次、env_bloom_hybrid 2 次、dist_75m_opencv 1 次）。
- 证据：ulimit -c unlimited 后捕获 4 个训练进程 core（/var/lib/apport/coredump/），gdb 显示**全部为同一故障点**：
  - #0 training::update_lightbar_track at src/lesson04_runtime.cpp:770
  - 故障地址 0x38，rdx=0（空指针）；4 个 core 指令完全相同
- 根因：第 770 行 PnpPose model_pose{selected->rotation_camera_object, selected->tvec_camera_m}; 中 selected 是 PnP 候选选择循环的产物；当所有候选都因 !finite/非正深度/超出重投影门限被过滤时 selected==nullptr，直接解引用崩溃。触发场景包括辉光（100% 复现）、7.5 m 远距、平移/混场长会话中的退化帧。
- 修复验证（验收官在独立 debug 构建完成，未改交付二进制）：在 770 行前加 selected 空指针检查并返回 miss；同一 bloom=0.5 环境 2×10 s 由"崩溃"变为"2/2 attempt 有效、无重启"，诊断变为 no feasible PnP candidate（降级而非崩溃）。
- 影响：官方 run_assessment.sh 默认 --attempt-retries 0，一次崩溃直接吃掉 25 分平移项两次机会之一；强光/远距现场风险更高。详见 evidence/stability/crash_root_cause.md。

### 7.2 其他稳定性证据

| 项 | 本轮数据 | 判断 |
|---|---|---|
| 仿真器关闭 SIGABRT | 10/23 会话在关闭时 SIGABRT（已知 Daedalus 行为，分数已导出） | 中风险：不污染成绩，但需固定"先 F9 导出再关窗"流程 |
| 会话方差 | 远静止 hybrid 两次 77.98/65.06（Δ12.9 DPS）；旋转两次 40.72/36.26 | 中风险：2 次取高能缓解，但远距 hybrid 方差大 |
| 场景切换 | 首轮混场会话（translation+rotation）连续崩溃 4 次，改单项会话后 0 崩溃 | 说明"混场长会话"是崩溃高发形态，现场连续四项测试需重点监控 |
| 依赖可移植性 | hybrid 需要 CUDA/torch/ultralytics/权重，权重与 ONNX 在仓库外同级目录；默认入口不自动选 hybrid yaml | 高风险（若用 hybrid 计分） |
| 槽位/证据 | 本报告所有官方 attempt 均通过 selected 槽位校验；但仓库 submission/ 中的旧矩阵标题仍写 Round 13/14/16，与 HEAD 不一致 | 中风险：验收前需重建证据包 |

### 7.3 配置与证据一致性缺陷（直接影响结论可信度）

| # | 问题 | 证据 | 影响 |
|---|---|---|---|
| C1 | target_filter.* 五项目前**不被读取**（lesson04_runtime.cpp:472 恒用默认 depth_sigma=350） | 代码检索；hybrid 专用 yaml 的 depth_sigma=600 无消费者 | Round 16/20 的"depth 600 提升 hybrid 平移"结论不可复现；hybrid 专用配置实际不生效 |
| C2 | sinusoid_window_ms 2.0/2.6 等价：MotionBank history_s 硬编码 1.6 s，拟合窗被截断 | include/motion_predictor.hpp:81、src/motion_predictor.cpp:255/293 | HEAD f03332a 声称"2.6 窗提升平移 94.2% vs 91.2%"不能归因于该参数，属会话噪声 |
| C3 | max_target_range_m 只有声明/YAML，无实现 | include/tracking_state.hpp:148；全仓库无使用点 | 不可宣称 8 m 上限 |
| C4 | hybrid yaml 的 coast_static_ms 重复定义（250 与 100） | configs/lesson05_tracking_hybrid.yaml:115,131 | 生效值依赖 yaml-cpp 版本，行为不确定 |
| C5 | hybrid 与 opencv 配置漂移（max_error 60 vs 80、缺 sinusoid_window 等） | 两 yaml diff | B 线成绩不可与 A 线直接比较；现场默认入口甚至不会加载 hybrid yaml |
| C6 | 归档证据滞后：round13/14/16 matrix.md 标题与数字不一致；hybrid 归档 run 全部使用 opencv yaml | 仓库 submission/ | 验收官无法按归档复算最终成绩；需以本轮证据包替代 |
| C7 | display=true 使 T3 优化不生效；Round 22 引用的 94.3%/95.4% 无法在归档中定位 | git show 8cd7f6b、全部 run 的 simulation.yaml | 部分报告结论口径错位 |
| C8 | aim_vertical_bias_mm=32、aim_lead_bias_ms=45 是按本机/本仿真标定的常数 | configs/lesson05_tracking.yaml | 换机器/换现场需重新标定，属过拟合风险 |

---

## 8. 对照《总结与考核》7 条参考方向

| # | 方向 | opencv 线 | hybrid 线 | 验收判断 |
|---|---|---|---|---|
| 1 | 数据集质量（修标注/补光照距离角度/难例/错误反推） | 部分：无标注，但用 GT 回放 + 734 帧离线扫描 + 伪配对双峰统计替代；仿真器 --audit-capture-out 通道已验证可用 | **未做**：未重训/未补数据，用课程预训练权重 | hybrid 数据迭代是最明确的未完成项 |
| 2 | 减小角点抖动 | 部分→已做分层归因（横向 0.30 px/竖直 1.88 px）与滤波；灯条亚像素精修已实现但真实渲染退化，默认关 | 同左 | 负结果保留，方向合理 |
| 3 | 改进位姿解算 | 部分：IPPE 双解 + 先验 + 时序候选 + 网格精修；IPPE/迭代/联合选解已做离线与闭环 A/B，无收益默认关；内参由仿真给定 | 同左 | 对照实验已完成（审计后补做） |
| 4 | 旋转整车建模 | ✓：转轴/半径/ω/相位/四槽位高度、命中时刻最正对选板、0.10 迟滞；|ω| 误差 <0.06 rad/s、转轴 <2 cm | 同左 | 本轮旋转模型覆盖率仅 43%–56%（可提升空间） |
| 5 | 弹道与延迟补偿 | 部分：实测弹速、image_age+aim_lead+45 ms 偏置；阻力模型不适用默认关；发布延迟 7–11 ms 未补偿 | 同左 | 延迟链路仍有明确缺口 |
| 6 | 性能与稳定 | 部分：ROI 兜底、重捕/coast、单测；未做 TensorRT/OpenVINO（非瓶颈）；processing 已超 60fps 预算 | 同左（+推理尾延迟） | P0 崩溃 + 实时余量为本轮主要问题 |
| 7 | 优化程序结构 | ✓：估计器独立模块 + 5 个 ctest + YAML 配置 + 离线归因工具 | 同左 | 工程结构是强项 |

结论：7 方向没有"全做"，但每条都有取舍依据与证据；真正影响 DPS 的缺口是 hybrid 数据/模型迭代、旋转模型覆盖率、实时链路余量，以及本轮新发现的崩溃缺陷。

---

## 9. 仍需解决的问题（按验收影响排序）

| 优先级 | 问题 | 为什么必须解决 | 建议动作 |
|---|---|---|---|
| **P0-1** | 训练进程空指针崩溃（lesson04_runtime.cpp:770） | 直接消耗 25 分平移项两次机会；辉光/远距 100% 复现；混场长会话高发 | 加 selected 空指针检查（验证代码见 stability/crash_root_cause.md）；补"bloom 回归测试"；ASAN 构建一轮 |
| **P0-2** | 用最终二进制重建四项证据包 | 仓库归档矩阵与 HEAD 不一致，验收官无法复算 | 以本轮证据包为模板，冻结二进制/配置哈希 + 槽位校验 + 退出码，重跑官方四项 |
| **P0-3** | 冻结现场配置与口径 | display/hybrid yaml/allow_fire/权重路径任一不同都会改变成绩或启动失败 | 现场包固定：build/training + opencv yaml + simulation.yaml + 启动命令 + 检查清单 |
| **P1-4** | 配置未生效项与双线漂移（C1–C5） | 多个已写入报告的"改动"实际未生效，答辩会被追问；B 线成绩不可比 | 让 target_filter/sinusoid_window 进 YAML 并启动时打印生效参数；清理重复键；同步双线配置 |
| **P1-5** | 旋转模型覆盖率/控制连续性 | 35 分权重的最大可改进项（模型生效时命中 95%+，未生效时 61%–71%） | 单灯条部分观测、估计器鲁棒化、重捕不清 history 等（Round 20 已列）；每次只上一条并做 QF 分层 A/B |
| **P1-6** | 实时链路余量（processing p50 19–22 ms > 16.7 ms） | 丢帧 10%–20%，旋转控制率只有 80%+ | 发布移入处理器线程（回收 8–10 ms）；mesh 精修降频/降维/解析雅可比；display=false 计分 |
| **P2-7** | hybrid 尾延迟与可移植性 | hybrid 不是更高精度策略，且依赖重 | 正式计分用 opencv；hybrid 只做演示，或把分类彻底异步化 |
| **P2-8** | 文档/证据一致性清理 | 过期注释与标题会误导现场操作 | 更新 hybrid_tracking_config.md、README 依赖、aim_lead_bias 注释、round14/16 matrix 标题 |
| **P2-9** | 方向 1/4 长期缺口（hybrid 数据迭代、EKF、每板半径、近远包线） | 对当前仿真器收益低，但答辩"下一步"需要 | 用 --audit-capture-out 生成带真值数据集微调 hybrid；近端包线做 mesh 精修门限适配 |

---

## 10. 验收结论与现场建议

**判定：有条件通过（需整改）。**

- **通过项**：四项功能完整、可复现；近/远静止 100% 命中、DPS 约 90（射频上限的 90%–100%）；平移 93.7% 命中 / 81.45 DPS；旋转 58.2% 命中 / 40.72 DPS，且已用逐发归因证明"瞄准链路接近上限、剩余主要是仿真器 QF"；相对于 11-24 冻结基线，平移与旋转的 DPS 分别提升约 +82% / +86%。
- **整改项**：P0 崩溃必须修复后才建议正式计分；配置未生效项与证据包需在 12.5/12.6 前处理完；旋转项要按"几何命中率 + QF 占比"汇报，避免用单次最好值宣传。
- **线选择**：正式计分用 **opencv 线**（无 GPU/权重/同级目录依赖，本轮四项均不劣于 hybrid）；hybrid 用于答辩与自由演示（编号稳定性、光照硬例）。
- **现场执行**：
  1. 启动前冻结配置与二进制哈希（见本报告头部）；确认 allow_fire 由监考配置决定；确认仿真器与 X11 正常。
  2. 启动：bash scripts/run_realtime.sh --mode opencv --fire（hybrid 演示需显式 --tracking configs/lesson05_tracking_hybrid.yaml）。
  3. 每项：清分 → 开始 → 20 s → 停止 → F9 导出 → 面板截图；每项 2 次取高；期间不碰键鼠。
  4. 崩溃处理：立即重启并利用第二次机会；记录退出码与 attempt 状态。
  5. 旋转项汇报模板：发射数 / Armor / Body / Environment / QueryFailure / 几何命中率 / QF 占比 / 面板命中率。

---

## 11. 证据索引与复现

- 完整证据包：**submission/final_acceptance_20261126/**
  - analysis/matrix.md、scoring_projection.md、metrics.md、metrics.json、runs.json、*_trace.txt
  - evidence/<run>/：run_summary.json、run.json、*_scores.json、*_timing.json、面板 PNG、录屏 MP4、provenance、config.toml、simulation.yaml、tracking_config.yaml
  - stability/crash_root_cause.md（P0 根因+修复验证）、core_backtraces.txt、fix_bloom_opencv_*.json/jsonl
  - demo/montage_*.png、cards_official.png（可视化对比）
  - videos/*.mp4（各 attempt 的 X11 窗口录屏）
  - SHA256SUMS、_manifest.json
- 只读分析依据：docs/acceptance_examiner_brief.md（文档综合）、docs/strategy_audit.md（代码审计）、docs/environment_matrix.md（环境矩阵）
- 复现命令（与验收同一口径）：

    source /opt/ros/humble/setup.bash
    source simulation/install_interfaces/setup.bash
    # 近/远静止
    bash experiments/run.sh --out DIR --detector opencv --tracking configs/lesson05_tracking.yaml \
      --scenes static --sim-set training.targets_x=-8.0 --seconds 20 --attempts 2 \
      --binary build/training --sim-yaml configs/simulation.yaml \
      --sim simulation/simulator/target/release/daedalus --lock --record
    # 平移（单项会话）
    bash experiments/run.sh --out DIR --detector opencv --tracking configs/lesson05_tracking.yaml \
      --scenes translation --sim-set training.targets_x=-6.5 \
      --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265 \
      --seconds 20 --attempts 2 --binary build/training --sim-yaml configs/simulation.yaml \
      --sim simulation/simulator/target/release/daedalus --lock --record
    # 旋转（单项会话）
    bash experiments/run.sh --out DIR --detector opencv --tracking configs/lesson05_tracking.yaml \
      --scenes rotation --sim-set training.targets_x=-6.5 --sim-set training.rotation_speed=2.0 \
      --seconds 20 --attempts 2 --binary build/training --sim-yaml configs/simulation.yaml \
      --sim simulation/simulator/target/release/daedalus --lock --record

> 说明：本报告全部为 2026-11-26 现场实测与只读分析；未修改交付代码、配置或仿真器计分物理。修复验证使用独立 debug 构建，不改变交付产物。
