# 神经网络（Pose/Hybrid）检测后端修复报告

作者：nn（工作副本 /home/minsu/RM/work-nn，全部改动经 experiments/staging/nn/ 交付并由 lead 合入主线）
日期：2026-11-24
范围：lessons/lesson03_detection.cpp 中 detect_hybrid 段及其内部辅助结构。**未改** detect_opencv / pair_light_masks / detect_pose / tracking / aiming / io / runtime / 仿真器 / 计分。

## 0. 结论摘要

- **根因不是「opencv proposal 为空」**，而是 pose 网络在仿真渲染上把 **蓝方 B4 判成红方 R4**：装甲板框和数字 4 都正确，队伍颜色判错；旧 hybrid 的 same-color 规则把唯一正确的预测丢弃，剩下蓝色预测是 IoU≈0.01 的 BS 假阳，过不了 overlap≥0.5 → 整个 proposal 被丢。第二根因：旧裁剪 context 只有 3.75/3.0，该尺度下 B4 的 digit 置信度中位数仅 0.11，即使允许颜色融合也过不了 0.55。
- **修复**：多尺度 context（3.75/7.0/9.5/6.0，成功尺度优先复用）+ **队伍颜色改用灯条掩码独立实测、网络只投数字**（数字 + 实测颜色合成类别）+ 几何防误检（IoU + 尺寸比 + 置信 + margin）+ **未确认时保留 opencv 几何 proposal 并标 class=-1（鲁棒回退，不宣称 NN 识别）** + 分类缓存（verified 2 s / rejected 300 ms，按 track 连续匹配）+ 每帧推理预算 3 + RM_HYBRID_LOG 门控逐 proposal 调试日志。
- **修复后三场景均可检测/开火**（此前 hybrid 平移 0 发射）。主线集成闭环（lead，二进制 9389ad3b，含 lead 的 tracking/firegate/c2g 改动，20 s × 2 attempts）：static 97.0/100.0%（DPS 80.0/88.0）、translation 92.3/85.2%（DPS 65.6/60.1）、rotation 44.9/34.6%（DPS 23.8/17.9），off_target 全 0。
- **与 opencv 的对比（如实）**：static 与 opencv 同级（DPS 差 <1%）；rotation 与 opencv 同级（DPS 约 92–95%）；**translation 命中率低约 8–12 pp、DPS 低约 10–20%**。原因见 4.3：hybrid 处理时延略高（proc p95 54–60 ms vs opencv 20–23 ms，fps 38–40 vs 52）+ 部分帧回退 class=-1，导致速度估计/提前量误差与开火门控（can_fire 58–68% vs 76–80%）下降。**不宣称与 opencv 完全持平**。
- 主要修复是「网络判数字 + 实测颜色合成类别 + 多尺度 + 回退」，**不是**网络队伍颜色识别；网络色通道在仿真渲染上不可信，已如实记录。

## 1. 现场证据（before，2026-11-24 submission/live_dual_20261124）

| 后端 | 场景 | shots | hits | acc% | DPS | off | fps | proc p50 ms | age p50 ms | 检测类别 |
|---|---|---|---|---|---|---|---|---|---|---|
| opencv | static 1/2 | 277/273 | 277/273 | 100/100 | 91.93/90.60 | 0/0 | 59.9/59.9 | 13.8/13.9 | 44.3/44.2 | unknown（几何 class=-1） |
| opencv | translation 1/2 | 258/263 | 253/247 | 98.06/93.92 | 83.95/81.97 | 0/0 | 59.3/59.8 | 14.0/14.2 | 45.6/45.5 | unknown |
| hybrid | static 1/2 | 270/267 | 270/267 | 100/100 | 89.60/88.58 | 0/0 | 39.9/38.8 | 23.4/24.0 | 62.4/62.9 | B3 |
| **hybrid** | **translation 1/2** | **0/0** | **0/0** | **0/0** | **0/0** | 0/0 | 40.3/41.2 | 20.2/20.0 | 60.4/59.3 | **空（1211/1238 帧 0 目标）** |

opencv 旋转冻结基线（lead 提供）：43.7–44.9%，DPS 18.9–19.9。

## 2. 根因定位（证据链）

### 2.1 离线无损语料复现（submission/lesson04_evidence/run04/part2c2_dataset_1794757461917841187-33555，240 张 1440x1080 无损 PNG，static 80 + translation 160 帧；GT 见 validation.json，scene 0=B3、scene 1=B4，与 simulation/simulator/src/training.rs 的 STATIC_3/TRANSLATING_4 一致）

用**旧 hybrid 规则**（contexts 3.75/3.0，same-color + IoU≥0.5 + conf≥0.55 + margin≥0.10）逐阶段回放：

| 帧组 | 帧数 | 旧规则 verified | 卡住阶段 | 「框对但颜色错」 |
|---|---|---|---|---|
| B3（static 靶） | 80 | **80/80** | - | - |
| B4（translation 靶） | 160 | **0/160** | insufficient_overlap 158、no_pose_candidate 36、color_mismatch 2、low_confidence 3 | **154**（153×R4、1×RO） |

典型帧（B4）：ctx3.75 → R4 conf=0.084 IoU=0.91（框精确命中），同时 BS conf=0.71 IoU=0.01；ctx3.0 → R4 conf=0.441 IoU=0.78。
→ 网络把 B4 精确框出、数字也读对（4），但队伍颜色判成红；旧规则 (class_id<7)!=blue 直接丢弃，其余蓝方预测 IoU 不足 → 整个 proposal 被丢。

### 2.2 多尺度扫描（颜色融合 + 尺寸比防护后，run04 每帧 verified）
| context | B3 | B4 | 备注 |
|---|---|---|---|
| 3.75 | 80/80 | 1/160 | B4 digit 置信度中位数 0.11，过不了 0.55 |
| 3.0 | 64/80 | 5/160 | |
| 6.0 | 11/80 | 92/160 | B4 digit 置信度中位数 0.57 |
| 7.0 | 79/80 | **123/160** | B4 中位数 0.67，wrong-digit=0 |
| 8.0 | 80/80 | 67/160 | |
| 9.5 | 1/80 | 45/160 | |

### 2.3 根因排序
事实：① B4 装甲板被网络正确框出（IoU 0.91–0.95）、数字 4 正确；② 队伍颜色被判成红（R4）；③ 旧规则因颜色不符丢弃；④ context 3.75 下 B4 置信度不足（0.11）。
推论：网络队伍颜色通道依赖课程数据集（真实比赛照片）的装甲板配色，而仿真渲染的蓝方板接近深灰+青色灯条，颜色线索与真实蓝方差大；B3 渲染恰好仍被判蓝。与「静止 B3 100%、平移 B4 0%」一致。
排除：opencv proposal 为空（否，B4 每帧 1–3 个 proposal）；运动模糊（否，静止语料同样颜色错）；重叠/颜色强度不足（否，IoU 0.78–0.95，|B−R|≈148）。

## 3. 修复实现

改动全部在 detect_hybrid 段；patch 见 staging/nn/lessons/lesson03_detection.patch。

### 3.1 变更函数/结构
- detect_hybrid()：重写为「多尺度 + 颜色融合 + 几何防护 + 回退保留 + 缓存」。
- 新增 struct HybridClassification（缓存条目）、bool plausible_plate_size()、double rect_overlap()、bool same_hybrid_track()。
- struct HybridObservation 扩展字段（blue / size_rejected / confirmed_scale 等，供 RM_HYBRID_LOG 与离线工具）。
- struct HybridOptions：crop_scales {3.75, 3.0} → **{3.75, 7.0, 9.5, 6.0}**。
- 新增 includes <fstream> <iomanip>。
- 未改：detect_opencv、pair_light_masks（lead 维护，本报告 patch 不含该函数；主线当前版本另含 far 的细条/远距离兜底，见 §5 备注）、detect_pose、src/pose_inference.cpp、include/pose_inference.hpp、scripts/pose_gpu_server.py。

### 3.2 设计要点
1. **多尺度**：context = 裁剪宽度 / 灯条跨度，按 preferred_scale → 3.75 → 7.0 → 9.5 → 6.0 依次；verified 即停并记住该尺度（下一帧优先，稳态 1 次推理）。
2. **颜色独立实测**：灯条掩码 ROI 均值 B−R，|B−R|≥25 才认为颜色可信；网络只取数字 digit = class_id % 7，最终类别 digit + (blue?0:7)。**网络不识别队伍颜色**。
3. **几何防误检**：预测/几何框 IoU≥0.5；宽比 ∈[0.70,1.35]、高比 ∈[0.60,1.80]（滤掉覆盖整块 ROI 的大框假阳）；融合后 conf≥0.55 且 margin≥0.10（top1−top2 digit）。
4. **鲁棒回退**：未 confirmed 时保留 opencv 几何 proposal，class_id=-1、confidence 保持几何评分。hybrid 返回检测数恒等于 opencv proposal 数（离线 count_mismatch=0），不掉检。
5. **缓存与预算**：verified 2 s / rejected 300 ms；track 连续匹配按中心位移（≤0.9 板宽/1.5 板高）+ 尺寸比；每帧最多 3 次网络推理，限制最坏帧耗时。
6. **可观测性**：RM_HYBRID_LOG=<path> 逐帧输出每 proposal outcome（verified/cached/cached_rejected/low_confidence/insufficient_overlap/no_pose_candidate/no_valid_crop/color_unknown）、crops、predictions、overlapping、size_rejected、class/conf/margin/scale。
7. **性能**：灯条颜色改在小 ROI 内建掩码取均值（旧实现每 proposal 分配/扫描整幅 1440×1080）。

### 3.3 在线接口/权重/设备（未改动）
- 权重 /home/minsu/RM/week3/week3_submission/03_improved_pose/weights/best.pt，sha256 e21b731f46ee78efed4e5ce046efb712d6ab00c0767bd9da9a78372e38f4fc8f。
- 对应 ONNX /home/minsu/RM/week3/week3_submission/04_dual_runtime/armor_pose_640.onnx sha256 d1f6190826a6f92f94e2a58840c67c47094e194cfb535b1aa7a88479600f615b（CPU fallback）。
- scripts/pose_gpu_server.py sha256 57548b3540186576ad86a33595af8e3cba0c1d4201578ae91230028f8ce633ee；RMP1/RMR1 unix socket，输入固定 1×3×640×640 float32（BGR→RGB /255，letterbox pad 114），输出 [1,26,80,80]/[1,26,40,40]/[1,26,20,20]；设备 RTX 5070 Laptop 8GB，fp32，单次 GPU 约 4.7–5.4 ms。
- **未重训模型**（多尺度+颜色融合已满足检测需求；重训留作后续）。

## 4. 验证

### 4.1 离线回放（生产代码 nn_hybrid_eval + 真实 GPU pose worker；使用 20:33 主线 lesson03 bdc7eadf；当前主线 0e90c1be 仅改动 pair_light_masks 大板拒绝的默认开关，detect_hybrid 段不变）
| 语料 | 帧组 | 帧数 | 帧有检测 | 帧含正确类别 | 正确类别目标数 | class=-1 目标数 | 其他类别目标数 |
|---|---|---|---|---|---|---|---|
| run04 无损 3m（稀疏回放） | B3 | 80 | 80 | **80/80** | 80 | 0 | 2（旁板） |
| run04 无损 3m | B4 | 160 | 160 | **145/160** | 145 | 52 | 8 |
| fresh 3m JPEG（~30 fps） | B3 | 438 | 438 | **438/438** | 438 | 116 | 169（旁板多判为 B5） |
| fresh 3m JPEG | B4 | 486 | 486 | **446/486** | 446 | 259 | 6 |
| fresh 4.5m JPEG | B3 | 474 | 474 | **465/474** | 465 | 45 | 1 |
| fresh 4.5m JPEG | B4 | 493 | 493 | **363/493** | 363 | 206 | 0 |
| fresh 6m JPEG | B3 | 599 | 488 | 457 | 457 | 211 | 108 |
| fresh 6m JPEG | B4 | 559 | 367 | 184 | 184 | 239 | 6 |
- 3m/4.5m 语料 hybrid 不丢 proposal（count_mismatch=0，检测数 == opencv proposal 数）。
- 4.5m 离线结论：静止 B3 帧 474/474 都有检测、465 帧类正确 → 相机外参（c2g）/瞄准改动只影响跟踪/瞄准，不影响检测层。
- 6m：far 的低阈值细条兜底（RM_FAR_RECOVERY，已并入主线，见 §5）使 6m 静止仍有检测；6m 的闭环命中以 far/主线最终结论为准（§7 局限 5）。

### 4.2 闭环仿真
主线集成二进制 9389ad3b（含 lead 的 tracking/firegate/c2g 改动；20 s × 2 attempts，off_target 全 0）：

| 场景 | attempt | acc% | DPS | 备注 |
|---|---|---|---|---|
| static | 1/2 | 97.0/100.0 | 80.0/88.0 | |
| translation | 1/2 | **92.3/85.2** | **65.6/60.1** | 修复前 0/0；opencv 97–99% → 低约 8–12 pp |
| rotation | 1/2 | 44.9/34.6 | 23.8/17.9 | 与 opencv 同级（opencv 冻结 43.7–44.9%，DPS 18.9–19.9） |

同代码副本对照（work-nn，源码与主线 lesson03 相同 f96aa60b，含 lead tracking/firegate/c2g；用于给时延/门控分解）：

| 场景 | 后端 | acc%(1/2) | DPS(1/2) | fps(1/2) | proc p50/p95 ms | age p50/p95 ms | can_fire% |
|---|---|---|---|---|---|---|---|
| static | hybrid | 100/100 | 89.40/88.98 | 47.0/46.9 | 19.2/29.5 | 61.7/77.7 | 100 |
| static | opencv | 100/100 | 88.41/89.48 | 51.6/51.6 | 18.5/21.9 | 59.2/69.1 | 100 |
| translation | hybrid | 90.91/89.12 | 69.54/65.06 | 38.1/40.3 | 20.3/59.6 | 67.3/104.8 | 68.1/57.9 |
| translation | opencv | 98.16/98.78 | 79.45/80.46 | 52.4/52.2 | 18.2/20.5 | 58.3/67.7 | 76.5/80.6 |
| rotation | hybrid | 41.12/37.84 | 21.85/20.86 | 46.8/47.6 | 18.6/31.0 | 60.1/81.0 | - |
| rotation | opencv | 44.04/41.51 | 23.84/21.85 | 53.6/54.7 | 17.9/21.4 | 57.4/68.0 | - |

### 4.3 translation 差距归因（同代码副本对照 + analyze_run.py 弹道/门控分析）
- 命中率差（90.9/89.1 vs 98.2/98.8）主要来自**瞄准精度/提前量误差**：hybrid 有 14–17 发命中车身（Body），opencv 仅 0–2 发；弹道上界分析显示若瞄准误差归零，hybrid translation 上界 DPS 70.0/66.1 ≈ 实测 69.5/65.1（即「少打」不是主要原因，主要是有少量偏出）。
- hybrid 处理时延略高：proc p50 +0.7~2.1 ms，但 **p95 尾部 54–60 ms（多尺度级联帧）vs opencv 20–23 ms**，fps 38–40 vs 52；age p50 +2~9 ms、p95 +8~37 ms → 速度估计与提前量误差变大。
- 开火门控：translation 写帧中 can_fire 68%/58% vs opencv 76%/80%（unsettled / measured_yaw_lag 占多数），进一步压低 DPS。
- 部分帧回退 class=-1（translation 目标 class 已知比例 68.9%/73.6%，其余为回退或旁板），本身不影响几何检测，但与处理时延叠加。

### 4.4 回退/类别统计（f_hyb3 RM_HYBRID_LOG）
| 场景 | proposal | verified | cached | cached_rejected | 其它失败（低置信/无候选/重叠） | 目标类别已知比例 |
|---|---|---|---|---|---|---|
| static 1 | 948 | 10 | 791 | 137 | 10 | 84.5% |
| static 2 | 947 | 8 | 724 | 199 | 14 | 77.5% |
| translation 1 | 987 | 24 | 684 | 260 | 19 | 68.9% |
| translation 2 | 1003 | 33 | 777 | 221 | 29 | 73.6% |
| rotation 1 | 861 | 37 | 783 | 16 | 25 | 95.2% |
- rotation 目标被识别为 B2（716/861 个 proposal；旁板偶有 B3/BS 混淆），跟踪/开火与 opencv 同级。

## 5. 文件清单与 sha256（staging/nn 与主线）
| 文件 | sha256 | 说明 |
|---|---|---|
| lessons/lesson03_detection.cpp（主线当前集成版 20:36） | 0e90c1bee4e8b9423367f0d66a75bb072a85db7ab2c1cae210cc6ceeee9d5c24 | 含 nn 的 detect_hybrid + lead 的 pair_light_masks + far 的细条/远距离兜底；非 nn 单方改动。离线回放用的是 20:33 版 bdc7eadf（差异仅 pair_light_masks 大板拒绝默认开关，detect_hybrid 不变） |
| lessons/lesson03_detection.patch | 4faa40e7d93b2566071adaa3ed26534215f35c92f0f5951fba6e7dfb0b964d7d | nn 相对 20:12 前主线版本的 diff（仅 detect_hybrid 段+includes），git apply -p1 可用 |
| experiments/tools/nn_hybrid_eval.cpp | 78567ab6d8c4362bb44f19a221e62f24836ef952d14c1c9c8874c3ab8b1fc0c2 | 生产代码离线回放/评估工具（新增） |
| experiments/tools/nn_probe.cpp | 6f8db23ea40c23225f0c6e9a9827a034a14f3acf8605a443e4b2e86c3d9fc3b0 | 逐 proposal 逐 context 网络预测诊断工具（新增，根因证据来源） |
| experiments/notes/nn_report.md | 见 SHA256SUMS | 本报告 |

备注：主线当前 lesson03（bdc7eadf）在 nn 合入后又包含 far 的 detect_opencv 远距离修复（pair_light_masks 细条兼容 + 连续空帧后低阈值兜底），该部分不属于 nn 改动，也不在 nn patch 中；nn 的 detect_hybrid 与 far 的 detect_opencv 互不改写、无冲突。

## 6. 复现命令

构建：
    source /opt/ros/humble/setup.bash && source <repo>/simulation/install_interfaces/setup.bash
    cmake -S <repo> -B <repo>/build-exp -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
    cmake --build <repo>/build-exp -j4

闭环（hybrid 自动起 CUDA pose worker；--out 必须不存在；--lock 全局串行）：
    bash <repo>/experiments/run.sh --out /tmp/runs/x_hyb3 --scenes static,translation,rotation \
      --seconds 20 --attempts 2 --binary <repo>/build-exp/training --detector hybrid --lock \
      --env RM_HYBRID_LOG=/tmp/runs/x_hyb3/hybrid_debug.jsonl
    bash <repo>/experiments/run.sh --out /tmp/runs/x_ocv3 --scenes static,translation,rotation \
      --seconds 20 --attempts 2 --binary <repo>/build-exp/training --detector opencv --lock
远距离加 --sim-set training.targets_x=-6.5（4.5 m）/ -5.0（6 m）；--images 可落原始图像供离线回放。

离线回放（用同一 GPU pose worker）：
    g++ -O2 -std=c++17 -I include -I . -I /usr/include/eigen3 experiments/tools/nn_hybrid_eval.cpp \
        src/pose_inference.cpp $(pkg-config --cflags --libs opencv4) -o build-exp/tools/nn_hybrid_eval
    python3 scripts/pose_gpu_server.py --weights <best.pt> --socket /tmp/pose.sock --ready /tmp/ready.json &
    RM_POSE_SOCKET=/tmp/pose.sock ./build-exp/tools/nn_hybrid_eval <manifest.jsonl> <out.jsonl>
运行分析（GT/弹道/门控，infra 提供）：python3 experiments/analyze_run.py /tmp/runs/x_hyb3

## 7. 局限与未解决问题（如实）
1. **网络队伍颜色通道在仿真渲染上不可信**（本报告根因）。当前用实测灯条颜色决定蓝/红、网络只提供数字；不能宣称「网络识别了 B4」。换真实相机/装甲板后需重新评估（真实数据上网络颜色通道可能更可靠）。
2. **translation 命中率/DPS 仍比 opencv 低约 8–12 pp / 10–20%**（§4.3）。主因是 hybrid 级联帧造成的时延尾部（p95 54–60 ms）与 can_fire 门控下降；后续候选改进：进一步削减级联帧（更长缓存 TTL/按 track 重验）、推理批处理/更小 socket 载荷、或把分类改为后台异步（不阻塞检测帧）。本次未实施（时间与稳定性考虑）。
3. **class 回退比例**：translation 目标类别已知约 69–74%，static 78–85%，rotation 95%；回退帧 class=-1 不影响几何检测/跟踪，但「hybrid 识别数字」的能力在这些帧不成立。旁板偶有错判（如旁板被判 B5 / 旋转旁板 BS）。
4. **未重训/微调模型**。多尺度+颜色融合已满足检测需求；若后续重训，需用仿真 GT 自动标注（离线），记录生成方法与数据 hash，且仿真 GT 绝不进入在线控制。
5. **6m 闭环结论待 far/主线最终验收**：nn 副本离线在 6m JPEG 语料上看到 far 的细条兜底使 6m 静止 488/599 帧有检测、457 帧类正确，但 nn 未跑 6m 闭环（锁让给最终验收）；6m DPS 以 far/主线为准，不在此下结论。
6. **采样限制**：离线回放用 JPEG（--images 落盘，quality 90），比在线原始图像更易产生伪 proposal（JPEG 伪灯条），故离线「其他类别目标数/回退数」偏多；类别正确率的帧级结论仍有效。闭环为 20 s × 2 attempts、单一 session，不能外推普遍性能。
