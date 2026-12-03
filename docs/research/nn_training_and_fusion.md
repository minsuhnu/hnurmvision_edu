# 神经网络模型本体、仿真域训练与几何融合调研

> 文件：docs/research/nn_training_and_fusion.md｜日期：2026-11-30｜范围：仅调研，未改任何代码/配置/文档，未编译、未跑仿真/训练/bench，未占用 GPU/X11（仅 nvidia-smi -L 只读查询设备）。文中数字凡未注明来源者均为"估计/待验证"。

## 1 结论先行与现状约束

**核心判断**：当前网络（14 类 + 4 角点、640 输入、26 通道）在控制链路里**只回填 class_id/confidence，角点被解码后丢弃**（`src/hybrid_classifier.cpp:161,380,451`；`lessons/lesson03_detection.cpp:354` 的 detect_pose 输出角点，但 hybrid_detection 只回填类别）。因此"把网络训得更准"本身对四项 DPS **零增益**；增益只能来自两件事：(a) **网络角点进入 PnP**，(b) **网络检测在几何丢检帧提供 proposal**。只有门控/回退/影子评估齐备才敢上计分线。

四条硬约束决定方案形状：

1. **分辨率预算**：实测 fx=1303.675、cx/cy=720/540、原生 1440×1080、畸变 D=0（`configs/simulation.yaml` 相机段；audit 元数据 camera.K_actual_from_projection）。由模型物点（小板 0.1258×0.0596 m、大板 0.2208×0.0596 m，`configs/lesson05_tracking_hybrid.yaml` models）计算像素尺寸：3/4.5/6 m 小板为 54.7×25.9 / 36.4×17.3 / 27.3×13.0 px；**送进 640 全帧后（scale=0.444）只剩 24×12 / 16×8 / 12×6 px**。结论：全帧 640 关键点在 4.5–6 m 不可能优于灯条几何；网络角点只能走 **ROI/crop 高分辨率**路线。
2. **评估域=仿真域**：计分在 Daedalus 内完成，要消除的是"课程真实照片权重→仿真渲染"的域偏移，而非 sim2real。`experiments/staging/nn/experiments/notes/nn_report.md` 已给证据：同一块板框对、数字读对，但网络把蓝方 B4 判成红方 R4，3.75 尺度下 digit 置信度中位数仅 0.11（6.0/7.0 尺度 0.57/0.67）。**仿真 GT 微调是直接收益，域随机化只是鲁棒性保险**。
3. **数据通道已存在但格式不通用**：`daedalus --audit-capture-out` 产出无损 PNG + 逐帧 JSON（内参、T_B_from_C、每板 4 角点 POSITION_O_planar_m、T_B_from_O、armor_label/armor_type），现有语料约 685 帧（run01 364 + run03 81 + run04 240，`submission/lesson04_evidence/`）；但 **metadata 无队伍颜色字段**，且当前 3 场景只出现 B2/B3/B4 蓝板（`simulation/simulator/src/training.rs:45,55`）。`--auto-gen` 产出 dataset/{images,label,depth}，label 是自定义 11 列 "color typ label x1..y4"（`simulation/simulator/src/dataset/writer.rs`），且 FOV=45°（f≈1738，auto_gen.rs:33）与考核 57.8° 不同、只生成蓝方 HERO。**两条通道都必须写转换器，不能直接喂 ultralytics。**
4. **训练与部署硬件**：RTX 5070 Laptop 8 GB（Blackwell，驱动 580.178.04）；仓库外训练记录显示 **YOLO26n-pose、960、batch 8、AMP、2048 训练图、60 epoch 共约 2417 s（≈40 min）**（week3_submission/03_improved_pose/runs/pose_960_local_amp/results.csv 的 time 列、03_实验记录/训练设置.yaml；环境 PyTorch 2.14.1+cu130 / Ultralytics 8.4.172）。8 GB 笔记本 sim 微调可行。

四项基线（`docs/acceptance_examiner_brief.md:13`）：近静止 3 m ≈90–92 DPS/100%，远静止 6 m ≈90–92/100%，平移 4.5 m ≈83–88/92–98%，旋转 4.5 m ≈41–46/56–61%。网络方案的收益必须按这四项分别估计，并默认"①近静止零收益"。

## 2 技术清单表

| # | 技术（一句话原理） | 文献/仓库 | 本项目落地接口 | 预期收益（①近静 ②远静 ③平移 ④旋转） | 成本 | 风险与仿真器适配 | 验证方法（A/B） |
|---|---|---|---|---|---|---|---|
| T1 | 用 audit 元数据把 GT 角点经 K 投影成 YOLO-pose 13 列标签（含角点排序/退化帧过滤），auto-gen 11 列另写转换器 | [UDS] [U26] | 新脚本 scripts/sim_gt_to_yolo.py（读 submission/lesson04_evidence/*/metadata、auto-gen 的 label/） | 无直接 DPS；后续训练前置 | 8 h | 无队伍颜色字段→只能按场景映射 B2/B3/B4；auto-gen 为 FOV45°/蓝 HERO，仅辅助 | 与 POSITION_O_planar_m 投影自检：重投影应 <0.01 px；3 m 直立靶人工核 TL/BL/BR/TR 顺序 |
| T2 | 离线影子评测台：检测/融合结果与 JSON 真值逐帧对齐，算角点 RMSE、PnP 中心误差、IPPE 错支率、重投影 | [CERES] | 新 experiments/pose_shadow_eval.cpp（复用 solve_pnp_observation）；CSV 供 analyze_run.py | 无 DPS；**决定 P1 是否启动**（先测现有权重，零训练） | 10 h | 685 帧足够 3/4.5/6 m 分层；旋转语料不足需补采 | 同语料比较 opencv / 网络 / 融合角点：corner RMSE、PnP 位置误差 p50/p95、错支率 |
| T3 | 训练配方固化：课程 best.pt 续训，AMP+AdamW+cos_lr、mosaic 0.5、close_mosaic 10、末段全解冻、多尺度 scale 至 1.8 覆盖 crop 放大 | [UDEF] [URECIPE] [UTIPS] | week3/yolo26_pose_rmvision/train_config.yaml 同级新 yaml | 间接：为 T6/T7 提供可复现基线 | 6 h（不含训练） | 8 GB：960/bs8 已验证；16 GB 内存下 workers 必须 0–2 | 复现课程 2560 图：box mAP50-95 0.6207、pose mAP50-95 0.7244（源 results.csv）±1% 视为通过 |
| T4 | TensorRT FP16 导出（协议不变）：torch fp32 worker 换 TRT engine，crop 推理 4.7–5.4 ms→约 1.5–2.5 ms（估计） | [UTRT] [UPOSE] | scripts/pose_gpu_server.py 增 --backend tensorrt（RMP1/RMR1 不动） | ③平移：降 p95、提高 can_fire（估计 +3–8 pp 命中 / 1–3 DPS，待验证）；①②基本无感 | 8 h | 必须在部署机 build；Blackwell 需 CUDA≥12.8 的 TRT（待验证）；raw-head 26 通道须自写 export | 同批图 torch vs TRT 输出最大绝对误差 <1e-3；闭环 2×20 s×2 次比 proc p95/fps/命中率 |
| T5 | 仿真 GT 数据规模化：4 场景×多次会话采集（PNG+JSON），按会话切 train/val 防近重复泄漏 | [DLR] [DRKEY] | --audit-capture-out（docs/round19_dataset_capture.md）+ config.toml [vision] 噪声/发光多档 | 间接；④旋转/②远静的主要数据来源 | 4 h 代码 + 无人值守 3–5 h | 每帧 PNG 约 1.5–2.3 MB，5000 帧约 8–11 GB；采集在仿真器进程内需避开计分 | 按 capture_sequence 整段划分；val 只放未参与训练会话 |
| T6 | 仿真域混合微调：sim GT（3–5k 帧）+ 课程真实 2560 图 1:1，从 best.pt 续训 40–60 epoch | [URECIPE] [KVISION] | 同训练入口；kpt_shape:[4,2],flip_idx:[3,2,1,0]（armor_pose.yaml 约定） | 修复仿真蓝板判红/数字低置信域偏移；对 DPS 无直接贡献（class 无消费者），为 T7 提供角点能力 | 12 h | 类别覆盖不全（仅 B2/B3/B4 蓝）→ 类别头退化；真实数据混训缓解，或 T7 走单类 | sim val（会话隔离）corner RMSE/pose mAP；真实 512 图 mAP 不低于基线 −1% |
| T7 | ROI 角点精修器：单类（armor）+4 关键点，输入几何 proposal 外扩 crop（context 3.75–9.5），640 推理 | [U26P] [KVISION] [RTMPOSE] | 新模型 + 第二 socket（RMP2）；或先复用现有 26 通道模型在 crop 上推理（零协议改动） | ④旋转：替代跨板伪配对/弱灯条角点，估计 +3–8 pp 命中、+2–5 DPS；②远静 +1–3 pp；③平移 +1–3；①0 | 16 h（数据 6 + 训练 4 + 集成 6） | crop 尺度分布与全帧训练不同，必须加 scale/translate 与背景替换（[KVISION] 0.85 背景/0.8 遮挡）；crop 保证 4 角在内 | 离线 3 m corner RMSE<1.5 px、4.5 m<3 px 才进 PnP；闭环 4 项×2 次，先 shadow 后启用 |
| T8 | 融合门控与角点加权：仅几何不可靠（灯条缺失/重投影差/比例异常）时用网络角点，且要求与几何一致+时序迟滞 | [PVNET] [SORT] | hybrid_classifier.cpp 的 HybridClassification 扩 corners[4]/kpt_conf；detection.nn_corner_fusion 开关 | 全局守门，保证"不劣化"；收益寄生于 T7 | 12 h | 默认关、失败回退 opencv；缓存只存 class/conf 需扩字段防串帧 | shadow 记录每帧 Δposition/Δyaw；阈值用 shadow 数据扫；验收 off_target=0 且四项不低基线 |
| T9 | 自适应测量协方差：角点残差/几何-网络一致性估计 σ_lat、σ_depth，替换常数 20/350 mm 进卡尔曼 | [CERES] [PVNET] | include/target_filter.hpp:20-21 + lesson04_runtime.cpp:1059 观测构造；σ_z=z²σ_px/(f·W) | ③平移/④旋转：速度估计更稳，估计 +1–3 DPS | 8 h | 常数已手工调优（lesson05_tracking.yaml:141-142），改 R 易回退；先用训练期统计标定系数 | 记录 R 与 innovation；A/B 平移/旋转各 2×20 s 比 best/mean 与 can_fire |
| T10 | 置信度温度标定：sim val 上单参数 T 缩放 14 类 logits，重扫 min_conf/margin | [TEMP] | hybrid_classifier.cpp 的 min_confidence 0.55/min_margin 0.10；或离线标定写回配置 | 无 DPS；改善 T8 门控与 class=-1 回退率，间接服务稳定性 | 4 h | sim/real 混合 val 校准曲线不同；需按来源分域标定 | ECE 前后对比 + 同阈值下 verified 率/误确认率 |
| T11 | 全帧 960/P2 小目标检测作 proposal 兜底（几何空帧补检测） | [U26] [U26P] | 需改 detect_pose 的 640 letterbox、pose_inference.cpp 协议、worker 的 INPUT_BYTES；先离线测 recall 上限 | ④旋转/②远静：若 recall 上限够，估计 +2–5 pp 命中；否则 0 | 20 h+ | 640→960 全链路改动（C++/worker/export）；8 GB 训练 960/bs8 可行但推理成本 +2.25× | 先在 685 帧 GT 上跑现有 640 权重测 recall@3/4.5/6 m；不足再训 960 |
| T12 | 关键点距离 NMS + 匈牙利关联（多板/多目标用全局最优替代贪心中心距） | [SORT] [KVISION] | lesson03_detection.cpp:431-443 的按类 IoU NMS→关键点距离 NMS；lesson04_runtime.cpp:750-790 贪心→匈牙利 | ④旋转估计 +0–2 DPS（换板期误关联） | 6 h | 单目标+四槽位模型已覆盖多数情况，收益边际；匈牙利易引入不稳定 | 离线重放旋转语料统计换板期错关联帧；闭环旋转 2×20 s |

## 3 关键公式与可直接实现的伪代码

**(a) GT→YOLO-pose 标签**（输入 audit JSON；输出每行 13 列，角点顺序与现有 armor_pose.yaml 一致：TL,BL,BR,TR）
```
for t in metadata.targets:
  R_BO, t_BO = t.T_B_from_O.matrix          # 存储约定 T_A_from_B
  R_CB, t_CB = inv(camera.T_B_from_C.matrix)  # C_from_B
  X_C = (R_CB @ (R_BO @ X_O.T + t_BO)) + t_CB
  uv  = [fx*X_C[0]/X_C[2]+cx, fy*X_C[1]/X_C[2]+cy]   # D=0，无畸变
  if 任一角越界(8..W-8, 8..H-8) or 凸包面积<80 or 短边<8px: skip
  # 排序：绕质心极角成环，起点取 x+y 最小，检查图像系顺时针(y 向下)；
  # 映射为 TL,BL,BR,TR；TL 不在左上/上下边不近似水平 → 标记可疑并人工抽检
  cls = color*7 + LABEL_MAP[t.armor_label]   # {1:0,2:1,3:2,4:3,255:4,5:5,6:6}；0/7 丢弃
  cx,cy,w,h = mean(uv), maxx-minx, maxy-miny；再 /W,/H 归一化
```
auto-gen 通道："color typ label x1..y4" 已归一化，但角点序由 sort_screen_points 决定，同样必须重排+过滤。

**(b) 关键点损失与增强**：YOLO-Pose 的 OKS 式[YOLOPOSE]、Ultralytics 实现 e=d²/(8(σA)²)，L=mean((1-e^{-e})·mask)，σ 默认均匀 1/N=0.25（4 点非 COCO 时，可用 kpt_oks_sigmas 覆盖）[ULOSS][UDS]；对 12–26 px 高的板建议扫 σ∈{0.05,0.1,0.25}，以角点 RMSE 而非 mAP 选型。可加 Wing（K-Vision ω=10,ε=2）与四边形结构损失 L_str=SmoothL1((p0+p2)/2,p̄)+SmoothL1((p1+p3)/2,p̄) [KVISION]。增强[UAUG]：mosaic=0.5、close_mosaic=10、scale=(0.3,1.8) 覆盖 crop 放大、fliplr=0（数字镜像非法）。

**(c) 融合门控（只有通过才允许网络角点进 PnP）**
```
G = (几何 4 端点齐全) and (reproj_geo <= 2.5px) and (bar_horizontal in [2.0,3.0])
if not G and nn.valid and nn.kpt_conf_min >= 0.55 and 连续2帧:
    agree = mean(|p_geo - p_nn|)
    if agree <= 6px and 凸包 and 1.5 <= w/h <= 6:
        w = clamp((6-agree)/6, 0, 1) * 0.8       # 上限 0.8，保留几何主权
        p_i = (1-w)*p_geo + w*p_nn             # 或仅替换缺失灯条侧的 2 点
        PnP: IPPE -> 若 RMSE>2.5px or z 不在 [2.5,7.5]m or |Δyaw|>20° -> 回退几何
```
默认 fallback_only=true、enable=false；每帧记录 shadow Δ，先离线/影子运行再启用。

**(d) 加权 PnP 与协方差**：最小化 Σ‖u_i-π(K,T,X_i)‖²_{W_i}，W_i=Σ_i^{-1}，Σ_θ≈(JᵀWJ)^{-1} [CERES][PVNET]；σ_x 由角点残差/一致性给，σ_z=z²σ_px/(fW)（W 为板宽；4.5 m 小板 σ_px=1 px 时约 12 cm，可解释常数 350 mm 偏保守）。位置协方差可直接进 TargetFilter 的 R，替代各向同性常数。

## 4 端到端流水线（仿真数据生成→训练→导出→C++ 融合）

**数据格式**（datasets/sim_pose_v1/）：images/train|val/*.png、labels/train|val/*.txt、sim_pose.yaml：
```yaml
path: /data/sim_pose_v1
train: images/train
val: images/val
kpt_shape: [4, 2]
flip_idx: [3, 2, 1, 0]
names: {0: B1, 1: B2, 2: B3, 3: B4, 4: B5, 5: BO, 6: BS,
        7: R1, 8: R2, 9: R3, 10: R4, 11: R5, 12: RO, 13: RS}
```
标签行：cls cx cy w h x1 y1 x2 y2 x3 y3 x4 y4（归一化，角点 TL,BL,BR,TR）。

**采集**：每场景（近静/远静/平移/旋转）跑 2–3 次会话，不同 [vision].noise_sigma（0/2/4）与 illuminance；DAEDALUS_AUDIT_MAX_FRAMES=1200 daedalus --audit-capture-out /data/sim_raw/<scene>_<id>；auto-gen 只作辅助（daedalus --auto-gen，1183 位姿、FOV 45°），转换后按 1:4 混入或只作预训练。**按 session 切分 train/val**（相邻帧近乎重复，禁止按帧随机切）。

**训练**（8 GB 实测可行的主配置）：
```bash
cd /home/minsu/RM/week3/yolo26_pose_rmvision
yolo pose train model=week3_submission/03_improved_pose/weights/best.pt data=sim_pose.yaml \
  imgsz=960 batch=8 epochs=60 amp=True optimizer=AdamW lr0=0.001 lrf=0.01 cos_lr=True \
  warmup_epochs=3 mosaic=0.5 close_mosaic=10 scale=0.3 translate=0.1 fliplr=0.0 \
  hsv_h=0.0 hsv_s=0.4 hsv_v=0.3 multi_scale=0.0 freeze=10 device=0 workers=0 cache=False \
  project=runs/pose name=sim_ft_960_b8
# 第二阶段解冻全部层再续训 20–40 epoch（freeze=null，resume）
yolo pose val model=runs/pose/sim_ft_960_b8/weights/best.pt data=sim_pose.yaml imgsz=960 batch=8 nms=False
```
8 GB 配置建议：

| 配置 | imgsz | batch | AMP | 说明 |
|---|---|---|---|---|
| 已验证 | 960 | 8 | True | 课程数据 2048 图 60 epoch≈40 min；sim 5k 图约 1.5–2 h |
| 稳妥起步 | 640 | 16 | True | 与现有部署协议一致，零 C++ 改动 |
| 上限试探 | 960 | 12 | True | 用 batch=-1（AutoBatch 目标 60% 显存）实测[UTIPS]；16 GB 内存下 workers≤2、cache=False |

**导出**：部署协议是固定 1×3×640×640、输出 [1,26,80,80]/[1,26,40,40]/[1,26,20,20]、命名 stride8/16/32（src/pose_inference.cpp、scripts/pose_gpu_server.py、hnurmvision_edu-model/scripts/export_pose.py 三处一致）。改 960 必须同步改这三处 + detect_pose 的 letterbox 常量，**建议先用 640 跑通**；ONNX 走现有 export_pose.py（opset 12、静态 shape 折叠[ONNXSIM]以兼容 OpenCV 4.5.4），TRT 用 trtexec --fp16 对同一 ONNX（或 --backend tensorrt 的 worker）；INT8 需校准数据且精度掉 3–7% mAP50-95[INT8]，不建议。

**C++ 融合接线（最小改动集）**：hybrid_classifier.cpp 的 HybridClassification 增加 corners[4]/kpt_conf/scale（缓存 TTL 语义不变）→ hybrid_detection 在门控通过时写 output[i].corners；配置加 detection.nn_corner_fusion.{enable,min_kpt_conf,max_agree_px,fallback_only,hyst_frames}（env RM_NN_CORNERS 覆盖）；lesson04_runtime.cpp:529-546 的 PnP 输入构造不改，融合在 detection 层完成；tracking_state.hpp 的 PnpCorrespondence 增加可选 weight，solve_pnp_observation 在 IPPE 初值后做 3 次加权 Gauss-Newton 精修（4 点、解析雅可比、<0.1 ms）。回退：任一硬门失败立即用几何角点，日志标 corner_source=geo|fused|nn 供 A/B 归因。

## 5 "不值得做"清单（明确否决）

1. **全帧 640 网络替代 OpenCV 计分前端**：4.5 m 板在 640 输入仅 16×8 px、6 m 仅 12×6 px，关键点不可能优于亚像素灯条；opencv 线已 90+ DPS，风险大、收益负。
2. **INT8 PTQ**：1.5–3.3× 加速但干净数据掉 3–7% mAP50-95[INT8]，Blackwell 显式量化工具链有兼容风险，而瓶颈不是这 1–2 ms。
3. **训练 m/l/x 或从零训练**：8 GB 放不下 960 的 m/l；数据仅数千帧，微调足够。
4. **为"域适应"上 GAN/Diffusion/CycleGAN**：评估域就是仿真域，没有真实域要跨越；噪声/模糊/背景等数据层增强性价比高一个量级。
5. **现在导出 RLE/σ 不确定性头做加权 PnP**：现 26 通道 raw-head 不含 sigma，export 与 worker 都要改（1–2 天）；先用"几何-网络一致性"做代理不确定性（T9）更便宜，留 P2。
6. **端到端位姿网络替代 PnP**：4 共面点 + IPPE 精度高、可解释、可回退；黑盒在验收中难解释且更难保证不劣化。
7. **hflip/mosaic=1.0 的暴力增强**：数字镜像样本非法；单目标仿真帧上高概率 mosaic 会拼出不存在的物理布局，应 0.5 且末段关闭。
8. **2×2 tiling 全帧推理**：4× 成本换边际 recall；先在 685 帧 GT 上测 recall 上限（T2/T11），不够再谈。

## 6 优先级排序

- **P0（1–3 天，无模型风险）**：T1 标签转换器 → T2 影子评测台（先用现有权重回答"网络角点能不能用"，零训练决策点）→ T3 8 GB 可复现基线 → T4 TensorRT FP16（协议不变，先吃时延收益）。
- **P1（1–2 周，收益主体）**：T5 仿真 GT 规模化（按会话切分）→ T6 混合微调 → T7 ROI 角点精修（先复用 26 通道模型跑 crop，再决定是否单类）→ T8 融合门控（默认关、shadow 先行）→ T9 自适应 R → T10 温度标定。
- **P2（择机）**：T11 960/P2 全帧兜底（需协议改造，先离线证伪/证实 recall）→ T12 匈牙利/关键点 NMS → RLE σ 头 → Structural/Wing 自训练（需改 ultralytics loss 源码）。

## 7 三个最强开源实现/论文拆解

1. **Ultralytics YOLO26-pose**（[U26][U26P][UPOSE]）：与项目同族。要点：双头原生 NMS-free、去 DFL、MuSGD+Progressive Loss+STAL（小目标正样本保底，对应 6 m 小板）；pose 头用 RLE 概率目标（论文称 COCO pose +7.2 AP vs YOLO11）；YOLO26n-pose 2.9 M 参数、T4 TensorRT10 1.8 ms、640 推理；OKS 式损失 + PoseTaskAlignedAssigner（OKS 混入 TAL 的 pair_overlaps）[ULOSS][UPR]。可抄：小目标分配、OKS 损失、close_mosaic 配方；不可照搬：默认导出带 decode/NMS，须保留项目 raw-head 导出。
2. **K-Vision（RM 装甲板关键点）**（[KVISION]）：最贴近的工程实现。要点：rosbag→清洗去重→类别均衡→按类切分→CPU 几何增强（旋转/缩放/透视/背景替换 0.85/遮挡 0.8）+GPU 光度增强（亮度 0.3–3.0、噪声 σ=25/255、bloom）；五段损失 Focal+DFL+Wing+0.5·OKS+0.2·Structural；EMA(0.999(1-e^{-u/480}))+余弦退火+AMP+梯度裁剪；PCK@5px 验证、关键点距离 NMS(15 px)、ONNX opset18+onnxsim。可抄：数据管线、光度增强、结构损失、PCK 指标；需改：13 类→本项目 14 类、单类精修器场景。
3. **RTMPose / rtmlib**（[RTMPOSE][RTMLIB]）：实时关键点 SOTA 参考。CSPNeXt + SimCC 坐标分类头；RTMPose-m 75.8 AP COCO、i7 CPU 90+ FPS、GTX1660Ti 430+ FPS；rtmlib 用 onnxruntime/OpenVINO/TensorRT 无 mmcv 部署。可抄：若 T2 证明回归头精度不够，下一招是 SimCC/高分辨率头；部署侧可抄其多后端抽象。

## 8 待验证与风险（必须写进验收口径）

- **待验证**：网络角点精度（T2 零训练可测，此前所有"角点进 PnP"收益均为估计）；640→960 协议改造、TRT 在 Blackwell 的可用版本、8 GB 下 960/bs12 显存。
- 类别覆盖：audit 数据只有 B2/B3/B4 蓝，14 类微调会退化；若 T7 走单类不受影响，但需与现有 classifier 共存（双 socket/双模型）。
- 题述 1600×900 与仓库实测 1440×1080 不一致（config.toml、audit 元数据）：**待核实**，本方案按 1440×1080 设计。
- 计分口径：B 线历史低于 opencv 线（平移低 8–12 pp 命中 / 10–20% DPS，源于时延与 class=-1 回退，见 nn_report.md §0）；本报告收益只在门控+回退+影子验证全部通过后计入，否则维持 opencv 计分。

## 9 参考链接

[U26] https://docs.ultralytics.com/models/yolo26.md ｜ [U26P] https://arxiv.org/abs/2606.03748 ｜ [UPOSE] https://docs.ultralytics.com/tasks/pose.md ｜ [UDS] https://docs.ultralytics.com/datasets/pose.md ｜ [ULOSS] https://github.com/ultralytics/ultralytics/blob/main/ultralytics/utils/loss.py ｜ [UPR] https://github.com/ultralytics/ultralytics/pull/26695 ｜ [UTIPS] https://docs.ultralytics.com/guides/model-training-tips.md ｜ [URECIPE] https://docs.ultralytics.com/guides/yolo26-training-recipe.md ｜ [UDEF] https://github.com/ultralytics/ultralytics/blob/main/ultralytics/cfg/default.yaml ｜ [UAUG] https://docs.ultralytics.com/guides/yolo-data-augmentation.md ｜ [UTRT] https://docs.ultralytics.com/integrations/tensorrt.md ｜ [INT8] https://arxiv.org/abs/2508.19600 ｜ [YOLOPOSE] https://arxiv.org/abs/2204.06806 ｜ [RTMPOSE] https://arxiv.org/abs/2303.07399 ｜ [RTMLIB] https://github.com/Tau-J/rtmlib ｜ [KVISION] https://github.com/Kielas520/K-Vision ｜ [TEMP] https://arxiv.org/abs/1706.04599 ｜ [SORT] https://arxiv.org/abs/1602.00763 ｜ [PVNET] https://arxiv.org/abs/1812.11788 ｜ [CERES] https://ceres-solver.readthedocs.io/latest/nnls_covariance.html ｜ [DRKEY] https://arxiv.org/abs/2010.08054 ｜ [DLR] https://elib.dlr.de/217954/1/1-s2.0-S0038092X25004918-main.pdf ｜ [SIM2REAL] https://www.sciencedirect.com/science/article/pii/S2212827126011455 ｜ [ONNXSIM] https://github.com/onnxsim/onnxsim
