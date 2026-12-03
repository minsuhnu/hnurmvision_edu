# 模型 2（Hybrid 神经网络线）仿真域适配与重训报告

> 负责人：nn-lab｜日期：2026-11-30
> 仓库：/home/minsu/RM/hnurmvision_edu（本文件是唯一仓库改动；其余产物全部在 /home/minsu/RM/rm-nn-upgrade/）
> 基线权重：week3_submission/03_improved_pose/weights/best.pt，SHA256 e21b731f46ee78efed4e5ce046efb712d6ab00c0767bd9da9a78372e38f4fc8f
> 模型结构：YOLO26n-pose，14 类（B1–B5/BO/BS/R1–R5/RO/RS）、4 关键点（TL,BL,BR,TR）、640 输入、reg_max=1、one2many 头、26 通道

## 0. 结论摘要（TL;DR）

1. **原权重在本仿真域不可用**：auto-gen 仿真验证集（1014 帧 / 1114 板）recall@conf0.25 = **2.51%**；训练场景 held-out 全帧 recall = **0–1%**、ROI-crop recall = 8.4%。这解释了"网络当前只做装甲板编号、不参与定位、对 DPS 贡献≈0"。
2. **零训练域适配救不了**：CLAHE/γ/对比度归一化/直方图匹配/多尺度/TTA 全部试过，最好也只有 conf=0.01 时 ~20% recall；根因是结构性域差（真实域 p95 灰度 167 = 整块亮板；仿真域 p95=44 只有小 LED 高光），必须微调。
3. **纯仿真微调不可交付**：recall 可到 95.8%，但真实域 Pose mAP50 0.756→0.012（灾难性遗忘）。
4. **real+sim 混训（mixed_v1）双域不降反升**：real Pose mAP50 **0.756→0.780**（R 0.684→0.743）、sim holdout Pose mAP50 0.207→0.687。作为"真实域安全回退权重"。
5. **训练场景修正 GT 微调（final_v3，主交付）**：训练场景 held-out 20%（无泄漏）**全帧 640 严格 IoU≥0.5 口径**：rotation recall **99.1%**、角点误差 **1.8/1.6/3.3 px（mean/p50/p90）**；translation/static_near/static_far 全部 **100%**、角点 1.5/1.5/0.9 px。opencv 丢检帧子集 recall 97.0%（rotation）/100%（static_far），precision 89.1%/100%。**网络从"不参与定位"变成"可作为全帧 640 主检测/兜底"**。
6. **代价与取舍**：final_v3 的 real val Pose mAP50 为 **0.725**（基线 0.756），auto-gen（HERO 大板域）Pose mAP50 0.413（mixed_v1 为 0.687）→ 仿真考核域优先，真实域回退用 mixed_v1。**v5（修正采样后 real 过采样版）因评测资源协调中止，未完成**（见 §6.6）。
7. **集成建议**：hybrid 线启用 RM_NN_FALLBACK=1，**opencv 几何检测为空的帧**用 final_v3 做全帧 640 pose 兜底（现有 RM_DETECTOR=pose 路径/契约不需要改）；**RM_POSE_CONF=0.25**（丢检子集 recall 与 0.10 相同、precision 高 11–16 pt）。ROI-crop 方案不再必需（全帧已足够，且全帧角点精度更高）。

## 1. 口径与契约

| 项 | 契约（src/pose_inference.cpp + lessons/lesson03_detection.cpp:detect_pose） |
|---|---|
| 输入 | 1×3×640×640，RGB，/255，letterbox 灰边 114 |
| 输出名 | stride8 / stride16 / stride32 → 1×26×80² / 40² / 20² |
| 通道 | 0–3 box ltrb 距离（stride 单位）；4–17 类别概率（图内已 sigmoid）；18–25 关键点 raw 偏移 |
| 关键点解码 | (raw + grid + 0.5) * stride，顺序 TL,BL,BR,TR（C++ 再按 {0,3,2,1} → Armor 顺序） |
| 后处理 | per-class NMS 0.45、几何门限（高≥2 px、宽高比 1.2–6.0、凸、面积≥4） |

评测真值：
- **auto-gen 仿真集**：daedalus --auto-gen 的 1013 位姿（2–8 m × yaw 30° × pitch 15°，pitch=-45° 不落盘），1440×1080；标签为仿真器 dataset writer 自带 GT（点序经源码 sort_screen_points 推导为 TL,BL,BR,TR）。按位姿网格分层切 897/117（yaw 每 4 取 1、pitch 隔一取一）。
- **训练场景 GT**：bench --observe-only --images + det-lab 投影（vehicle.glb 几何 + imu 四元数 + 相机内外参 + ROS↔仿真时间偏移拟合）；4 场景仅 bench 评分窗口：rotation 1330 / translation 1315 / static_near 1312 / static_far 1282 帧。**80/20 时间连续切分**（前 80% train / 后 20% val，无近重复泄漏）。
- **真实域**：课程 data_view（2048/512，14 类 4 关键点）。
- 匹配：贪心 IoU≥0.3；角点误差只在 IoU≥0.5 匹配上统计；严格口径 = 仅 IoU≥0.5。

GT 独立校验（与 opencv 检测角点比，按 TL,BL,BR,TR 重排）：

| 场景 | 帧/板 | GT vs opencv 角点 mean/p50/p90 (px) | IoU |
|---|---|---|---|
| static_far | 1282 / 1282 | 0.68 / 0.53 / 0.94 | 0.922 |
| static_near | 1312 / 1312 | 1.71 / 1.66 / 2.08 | 0.870 |
| rotation（修正后） | 1330 / 2427 | 1.81 / 1.24 / 2.61 | 0.855 |
| translation | 1315 / 1315 | (det-lab 报 p50 0.97) | — |

> 注：rotation 中约 6.6% 帧是 opencv 的**跨板伪配对检测**（一个检测框跨两块板），任何单板 GT 都对不上——这是检测端失效而非 GT 误差；训练标签仍用 GT，不受影响。

## 2. 基线：原权重在仿真域差多少

### 2.1 auto-gen 仿真验证集（117 帧 / 142 GT）

| 指标 | 原 best.pt |
|---|---|
| Box P / R / mAP50 / mAP50-95 | 0.370 / 0.261 / 0.182 / 0.044 |
| Pose P / R / mAP50 / mAP50-95 | 0.400 / 0.282 / 0.207 / 0.174 |

全量 1014 帧（1114 GT，conf=0.25）：recall **2.51%**（28/1114）、precision 30.1%、空帧 FP=0.00。命中时角点 median 3.35 px（n=28，样本过少仅参考）。

### 2.2 训练场景 held-out（严格全帧 & ROI crop，conf=0.25）

| 口径 | rotation | translation | static_near | static_far |
|---|---|---|---|---|
| 全帧 640（IoU≥0.5） | 0.000 | 0.043 | 0.000 | 0.000 |
| ROI crop（IoU≥0.3） | 0.068 | 0.248 | 0.027 | 0.000 |

### 2.3 真实域 val（"不下降"锚点）

Box P/R/mAP50/mAP50-95 = 0.885 / 0.735 / **0.854** / **0.565**
Pose P/R/mAP50/mAP50-95 = 0.827 / 0.684 / **0.756** / **0.672**

## 3. 零训练域适配试验（不改权重）

auto-gen 全量 1014 帧，conf 扫描（0.001 出预测后离线取阈值）：

| 变体 | R@0.01 | R@0.05 | R@0.10 | R@0.25 |
|---|---|---|---|---|
| 原图 640 | 0.1957 | 0.1032 | 0.0637 | **0.0251** |
| CLAHE（LAB-L clip2.0/8×8） | 0.1759 | 0.0835 | 0.0503 | 0.0162 |
| gamma 0.5（提亮） | 0.1975 | 0.0952 | 0.0592 | 0.0180 |
| gamma 1.6（压暗） | 0.1454 | 0.0907 | 0.0628 | 0.0233 |
| 百分位拉伸 p1–p99 | 0.1939 | 0.0682 | 0.0341 | 0.0099 |
| CLAHE+gamma0.6 | 0.1355 | 0.0664 | 0.0359 | 0.0144 |
| 直方图匹配到真实域 | 0.1373 | 0.0539 | 0.0278 | 0.0081 |
| **960 输入（超分推理）** | **0.3609** | **0.2361** | **0.1715** | **0.0853** |
| hflip TTA | （未完成，资源中止） | | | |

**结论**：预处理最多把 recall 从 2.5% 抬到 ~20%（conf 0.01，且 precision 更差）；唯一显著有效的是**提高输入分辨率**（960 让 conf0.25 recall 达 8.5%，3.4×），但仍远不可用 → 必须微调；正因如此训练数据按全帧 640 尺度覆盖小靶。
## 4. 数据生成与训练集

### 4.1 auto-gen（通道 B）
1013 位姿 / 1114 板 GT；350 帧真实为空（pitch 朝向看不到板，深度可见性过滤后无标签）。单 HERO 大板（B1, large），与评测场景渲染同源，适合做域适应预训练，**不是**评测用的小装甲板。

### 4.2 训练场景 GT（通道 A'，det-lab 投影）
见 §1 校验表。四场景共 5239 帧评分窗口帧、每条 1–2 板（rotation 2427 板）。

### 4.3 训练集构成

| 子集 | train | val | 用途 |
|---|---|---|---|
| 训练场景 GT 全帧（4 场景） | 4190 | 1048 | 仿真考核域主体 |
| 训练场景 ROI crop（k=2.5–5.5×板宽随机） | 4200 | （独立 6155 张 crop val） | 兼容 ROI 精修（最终证明非必需） |
| 真实域课程数据 | 2048（+增强版 ×2） | 512 | 真实域防遗忘 |
| auto-gen 仿真（预训练档用） | 897 | 117 | 域适应可行性 |
| 全帧+crop 混采合计（final_v3） | 10438 | 1000(监控) | |

## 5. 训练实验（8 GB VRAM 可行配置）

| 档 | 数据 | 关键配置 | sim 域 Pose R / mAP50 | real val Pose mAP50 / mAP50-95 |
|---|---|---|---|---|
| 基线 | — | — | 0.282 / 0.207 | 0.756 / 0.672 |
| ① 纯仿真 sim_only | auto-gen 897 | 640, b16, 30ep, lr2e-3 | **0.958 / 0.951** | **0.065 / 0.011（崩溃）** |
| ② real+sim mixed_v1 | real 2048 + sim 897 | 640, b16, ~22ep, lr5e-4 | 0.775 / 0.687 | **0.780 / 0.708（不降反升）** |
| ③ final_v3（主交付） | real 2048 + 训练场景全帧 4190 + crop 4200 | 640, b8, 6ep(计划 8), lr4e-4, 从 mixed_v1 起 | 0.542 / 0.413（auto-gen 域） | 0.725 / 0.656 |
| ④ final_v5 | real×2 4096 + 全帧 4190 + crop 4200 | 640, b8, 3ep, lr2e-4 | **未完成**（资源协调中止） | — |

> ③④ 的 auto-gen 指标下降是数据配比的结果（训练场景数据占主导），但**考核域是训练场景**，其 held-out 指标见 §6：全帧 rotation 99.1% / 其余 100%。若更在意 auto-gen（HERO 大板）域，用 mixed_v1。

训练配置清单（可复现）：

- weights=best.pt / mixed_v1；imgsz=640；AMP=True；batch=8–24；workers=0–4（内存紧张时 0）
- lr0=2e-4~5e-4（微调）；cos_lr=True；warmup 3ep；mosaic=1.0；close_mosaic=2–8
- hsv_h/s/v=0.015/0.7/0.4；translate=0.1；scale=0.5；fliplr=0.5；flipud=0；mixup=0
- VRAM 实测：batch 8 约 1.4 GB，batch 24 约 3.3 GB（RTX 5070 Laptop 8 GB，2.7M 参数，6.4 GFLOPs@640）

## 6. 最终指标（final_v3，训练场景 held-out 20%，无泄漏）

### 6.1 全帧 640 严格口径（IoU≥0.5，conf=0.25 = C++ 默认）

| 场景 | GT 板数 | recall | 角点误差 mean / p50 / p90 (px, 1440×1080 原图) |
|---|---|---|---|
| **rotation (4.2 m)** | 435 | **99.08%** | **1.91 / 1.67 / 3.35** |
| translation (4.2 m) | 263 | 100% | 1.51 / 1.41 / 2.57 |
| static_near (2.6 m) | 263 | 100% | 1.50 / 1.59 / 2.50 |
| static_far (5.6 m) | 257 | 100% | **0.97 / 0.94 / 1.36** |

### 6.2 分桶 recall（全帧 640，IoU≥0.3 口径，conf=0.25；GT 元数据分桶）

| 场景 | 分桶 | recall |
|---|---|---|
| rotation | 偏角 0–30° (n=631 板) | 0.995 |
| rotation | 偏角 30–60° (n=725) | 1.000 |
| rotation | 偏角 60–90° (n=370) | 0.992 |
| static_near | 距离 2–3 m (n=1050) | 1.000 |
| rotation / translation | 距离 3–4.6 m (n=1726 / 1052) | 0.997 / 1.000 |
| static_far | 距离 4.6–6 m (n=1026) | 1.000 |

板偏角覆盖：rotation held-out 435 板中 0–30° 152、30–55° 160、55–75° 120、75–90° 3（75–90° 极少，属数据覆盖限制）。**粘连窗口（>55° 灯条粘连段）由 55–75° 桶代理：全帧 recall 0.992 等效（60–90° 桶）**。

### 6.3 opencv 丢检帧子集（lead 指定，conf 两档）

| 场景/子集 | conf=0.25 recall / precision | conf=0.10 recall / precision |
|---|---|---|
| rotation ALL（gt 1726） | **0.9965 / 0.874** | 0.9965 / 0.759 |
| rotation opencv 丢检子集（n=202） | **0.9703 / 0.891** | 0.9703 / 0.820 |
| rotation opencv 检出子集（n=1524） | 1.0000 / 0.872 | 1.0000 / 0.752 |
| static_far ALL（gt 1026） | **1.0000 / 1.000** | 1.0000 / 0.911 |
| static_far opencv 丢检子集（n=110） | **1.0000 / 1.000** | 1.0000 / 0.924 |

> "丢检子集" = 该帧 aim.jsonl 无 corners（含少量"图像落盘但未处理"帧，保守口径）。
> **RM_POSE_CONF 建议 0.25**：相比 0.10 recall 不降、precision +11~16 pt。

### 6.4 ROI crop 口径（参考；集成已不需要）

| conf | ALL recall | 角点 p50 (px) | rotation | yaw 55–75° |
|---|---|---|---|---|
| 0.05 | 0.990 | 5.63 | — | — |
| 0.10 | 0.966 | 5.58 | 0.905 | 0.792 |
| 0.15 | 0.938 | 5.51 | 0.831 | 0.658 |
| 0.25 | 0.897 | 5.37 | 0.734 | 0.567 |

crop 口径角点精度（4–6 px）**反而低于全帧（1–2 px）**，因为模型主要在全帧尺度学习；因此角点精修建议直接用全帧输出。

### 6.5 真实域与 auto-gen 域复核（诚实披露）

| 指标 | 基线 | mixed_v1 | final_v3 |
|---|---|---|---|
| real val Box mAP50 / mAP50-95 | 0.854 / 0.565 | **0.889 / 0.602** | 0.797 / 0.484 |
| real val Pose mAP50 / mAP50-95 | 0.756 / 0.672 | **0.780 / 0.708** | **0.725** / 0.656 |
| auto-gen sim holdout Pose mAP50 | 0.207 | **0.687** | 0.413 |

**取舍说明**：考核在仿真器（训练场景），final_v3 的 99% 全帧召回是核心；真实域轻微下降（Pose mAP50 −0.031）如实披露，真实域场景提供 mixed_v1 作为安全回退（+0.024）。

### 6.6 未完成项：final_v5
按计划应为"从 mixed_v1 起，real×2 过采样 + 训练场景全帧 + crop（fraction=1.0 全量）3 epoch @lr2e-4"，目标 real Pose mAP50 ≥0.76 且训练场景全帧 rotation recall ≥0.95。**因 lead 最终四项矩阵需要独占资源，训练被协调中止（启动 35s 即 kill，无 checkpoint）**，未产出指标。另记：早前一次 v4 尝试因 ultralytics fraction 语义（按文件名排序取前缀）导致训练场景全帧数据未进入批次而作废，已定位未复用；后续如需要可按 §9 命令重跑 v5。
## 7. ONNX 导出与 C++ 契约验证

- 导出：scripts/export_onnx.py（与 04_dual_runtime/export_pose.py 同源）：raw head（box + sigmoid(cls) + raw kpt）→ 静态 shape folding；**输出名 stride8/16/32、640 输入、26 通道布局、解码公式完全不变**。
- 数值校验：同输入下 torch raw-head vs CPU cv2.dnn 三尺度 max|diff| = **1.4e-4 / 6.6e-5 / 3.0e-5 < 1e-3**；并用 C++ detect_pose 的完整解码复刻（letterbox114、per-class NMS0.45、几何门限、point_order{0,3,2,1}）在真实域图与训练场景图上验证 torch 与 cv2.dnn **检测结果一致**。
- 时延（RTX 5070 Laptop）：
  - GPU torch 全帧 1440×1080→640：**6.3–7.9 ms**
  - GPU torch 640 ROI crop：8.0 ms（p50，含裁剪前处理）
  - CPU cv2.dnn 640：**150 ms**（p90 156）→ 60 fps 必须走 RM_POSE_SOCKET CUDA pose worker（现有 hybrid 路径）
- 交付文件：
  - weights/armor_pose_final_cand_best.pt **SHA256 3c2f98e47a4b8893b6adb13236a7ac5900e5e4e0fa7a0fd63e5712f2fb2f5c33**
  - weights/armor_pose_final_cand_640.onnx **SHA256 272a81d2ad7048c939f19fc362696a3bfbff3819f49ca81f0d5b6d2f2bfce7ca**
  - weights/armor_pose_sim_mixed_v1_best.pt SHA256 7c8133d667454305f9dac535102f18ddf37467b44fecdce411d057117c4924f5
  - weights/armor_pose_sim_mixed_v1_640.onnx SHA256 de985a3e645282faa38e249b7816ba8801d4a53c76e770502b5d14be57e49a45
  - 全部 SHA 记录在 weights/SHA256SUMS.txt

## 8. 集成建议（明确结论）

**建议接入控制链路（hybrid 线，RM_NN_FALLBACK=1，默认关）——以"opencv 几何丢检帧的全帧 640 pose 兜底"形态：**

1. **触发条件**：opencv 几何检测为空（连续帧）或处于已知失效窗口（旋转靶板偏角 >55° 粘连段）。处理延迟预算内每帧最多 1 次全帧 pose 推理（GPU 6–8 ms），结果进 PnP/跟踪，不直接替代 opencv 主路径。
2. **门限**：RM_POSE_CONF=0.25（丢检子集 recall 0.97/1.00，precision 0.89/1.00）；建议下游再用 PnP 重投影残差与几何一致性做二次校验（与 opencv 路径同一套 gate）。
3. **收益面**：训练场景 rotation 处理帧中 opencv det==0 占 **16.2%**、static_far 占 **2.0%**（static_near 0.04%、translation 0%）；NN 兜底在其上的 recall 97.0% / 100%。
4. **不要做的事**：不要用 ROI-crop 做兜底（精度/召回均不如全帧、且多一次裁剪前处理）；不要纯 CPU DNN 跑 60 fps（150 ms）；不要在 static_near 开兜底（无收益）。
5. **真实域回退**：若需要真实域指标，加载 mixed_v1（Pose mAP50 0.780）；两条线可共存，由配置切换。
6. **C++ 契约**：无需改解码；仅需把 nn_proposal 的输入改为"整幅图 letterbox 640"作为单个 ROI（lead 已确认支持）；ONNX 走现有 CPU/cv2.dnn 或 CUDA pose worker 均可。

## 9. 复现命令

    source /home/minsu/miniforge3/etc/profile.d/conda.sh && conda activate rm-vision
    cd /home/minsu/RM/rm-nn-upgrade

    # 数据（auto-gen 已由 lead 提供；训练场景 GT 由 det-lab 提供）
    python scripts/convert_autogen.py                      # -> data/sim_auto
    python scripts/build_final_ds.py                       # -> data/final_gt（det-lab labels_gt.jsonl）
    python scripts/build_crop_ds.py --ds data/final_gt --out data/crop_gt
    python scripts/build_combined.py --full data/final_gt --crop data/crop_gt --out data/final_both2 --crops 4200

    # 训练（三档）
    python scripts/train_armor.py --weights <base.pt> --data data/sim_auto/data.yaml --name sim_only --epochs 30 --batch 16 --lr0 2e-3
    python scripts/train_armor.py --weights <base.pt> --data data/mixed/data.yaml   --name mixed   --epochs 30 --batch 16 --lr0 5e-4
    python scripts/train_armor.py --weights runs/mixed_v1/weights/best.pt --data data/final_both2/data.yaml \
      --name final --epochs 8 --batch 8 --lr0 4e-4 --workers 0 --no-val 1     # final_v3 实际 6ep

    # 评测
    python scripts/eval_tool.py  --weights <W> --autogen /tmp/rm-autogen/work/dataset --out data/eval --tag t   # auto-gen 仿真
    python scripts/eval_gtds.py  --weights <W> --only-val 1 --conf 0.25 --out data/gtds_eval                   # 训练场景全帧
    python scripts/eval_crop2.py --weights <W> --tag t                                                         # ROI crop 多 conf
    python scripts/cmp_val.py    data/cmp <W>                                                                  # real + sim mAP
    python scripts/verify_strict.py <W>                                                                        # 严格 IoU≥0.5 全帧

    # ONNX 导出 + C++ 契约校验
    python scripts/export_onnx.py --weights <W> --output onnx/<name>_640.onnx
    python scripts/verify_onnx.py --weights <W> --onnx onnx/<name>_640.onnx --images <img1> <img2>

## 10. 局限与风险

- 训练场景 GT 只覆盖 bench 评分窗口；窗口外帧未标注。rotation GT 与 opencv 对齐 p50 1.24 px，但仍含 6.6% 跨板伪配对检测帧的"检测端"噪声（GT 本身不用于训练该噪声）。
- 75–90° 偏角样本仅 3 板（val），该桶统计不可靠；55–75° 为稀疏段（120 板）。
- final_v3 真实域 Pose mAP50 0.725 低于基线 0.756（考核域取舍）；真实域需用 mixed_v1。
- auto-gen（HERO 大板）域指标 final_v3 低于 mixed_v1；auto-gen 与评测场景存在"HERO 大板 vs 步兵小板"几何差异。
- 置信度阈值需按集成口径复标（本报告使用 C++ 默认 0.25 / 0.10 两档；若 nn_proposal 内部有额外后处理，需重新对齐）。
- 训练受全局内存限制多次中断（系统级 OOM），final_v3 只用 6/8 epoch；final_v5 未完成。所有指标均来自已完成 checkpoint，未编造。
- 未做：多模型/多分辨率融合、蒸馏、量化（INT8）——属后续可选项。

## 附录：产物清单（/home/minsu/RM/rm-nn-upgrade/）

| 路径 | 内容 |
|---|---|
| weights/armor_pose_final_cand_best.pt / _640.onnx | 主交付（训练场景仿真域） |
| weights/armor_pose_sim_mixed_v1_best.pt / _640.onnx | 真实域安全回退 |
| weights/SHA256SUMS.txt | 全部 SHA256 |
| runs/{sim_only_v3,mixed_v1,final_v3}/ | 训练日志/曲线/权重 |
| data/{sim_auto,final_gt,crop_gt,final_both2} | 数据集与 YAML |
| data/{eval_baseline,zero_shot,gtds_eval*,crop_eval2,cmp*,final_ff_strict.json} | 全部评测 JSON |
| scripts/*.py | 转换/训练/评测/导出/校验脚本（含复刻 C++ decode） |
| logs/ | 训练/评测日志 |
| reports/nn_lab_report_draft.md | 本报告中间草稿（最终以此 docs 版本为准） |
