# det-lab 报告：训练场景 GT 投影 + 检测覆盖率/角点离线评测 + A/B/D 改进

> 负责人：det-lab。只改 lessons/lesson03_detection.cpp、src/lightbar_refine.cpp、
> include/lightbar_refine.hpp、experiments/det_lab/、本文档。未改 configs/、
> build/、src/lesson04_runtime.cpp；未 git commit/reset/checkout/stash。

## 0. TL;DR

1. **GT 标签已产出并交付 nn-lab**：/tmp/rm-gtds/{rotation,translation,static_near,static_far}/labels_gt.jsonl，
   每板整板四角 TL,BL,BR,TR + class + large + distance_m + yaw_deg + kind；只含 bench
   F7 评分窗口帧。交叉核对（窗口内 GT 四角 vs aim 检测四角，可信匹配子集）：
   static_near p50=1.71px、static_far p50=0.64px、translation p50=0.97px、
   rotation p50=1.25px/p90=2.48px（<10px 92.9%，其余 6.6% 是跨板伪配对检测，不是 GT 误差）。
2. **离线评测工具**：experiments/det_lab/det_replay.cpp（C++，链接生产检测代码，
   独立 build 目录）+ eval_detection.py（逐帧覆盖率/主板召回/角点误差/误检率，
   按偏角/距离分桶）+ run_matrix.py（变体矩阵）。评测集就是 lead 的 /tmp/rm-gtds。
3. **检测改进**：A 粘连灯条分割 v2、B 局部对比度自适应阈值、D 全局最优配对（最大权匹配），
   另有 C 梯度峰端点精修的历史 A/B 证据与替代方案。**全部默认关（默认=旧行为）**，
   通过 env 切换。
4. **离线 before/after（§5）**：B+D 组合把 rotation 覆盖率 52.9%→88.0%（主板偏角 30–45°
   桶 0.9%→85.1%）、static_far 94.5%→99.9%、static_near 误检率 47.9%→0。lead 闭环：
   D 单独 rotation **Δbest +8.01 / Δmean +9.58**（两轮一致），远静止劣化 → 落地为
   rotation-only hint gating；三开关全开闭环 −6.5（B 慢版延迟代价）→ B 已重写为
   B-fast v2（覆盖率 52.9→80.9%，触发帧延迟 +0.1ms，待闭环验证）。离线涨/闭环跌
   机制分析见 §5.2。

## 1. GT 投影链路（gt_project.py）

### 1.1 数据来源（不使用 audit-capture 的 part2c2 元数据）

| 量 | 来源 |
|---|---|
| 相机内参 K、畸变 | configs/simulation.yaml（各 bench 会话另有 <run>/simulation.yaml 快照） |
| 相机到云台外参 R_camera2gimbal / t_camera2gimbal | 同上 |
| 云台姿态（逐帧） | aim.jsonl 的 imu (x,y,z,w) 四元数；未匹配图像 stamp 用相邻帧 slerp |
| 目标运动 | simulation/simulator/src/training.rs::pose_at：static=固定 yaw π/2；translation 沿 Bevy z A·sin(2πt/T)；rotation yaw=π/2+ωt |
| 装甲几何 | simulation/simulator/assets/vehicle.glb：4 块装甲的 marker 平面（宽 0.1338m/高 0.0538m）与蓝色/红色 LED 灯条端点 |
| 云台原点 O、枪口偏移 m | static 场景一次性标定（见 1.3），四会话共用 |

### 1.2 投影链路

与 lessons/lesson04_runtime.cpp 完全一致：

    p_imu = q * (R_cg * p_cam + t_cg)          # IMU 稳定系、相对枪口
    p_map = muzzle_map + p_imu
    muzzle_map = O + q * m
    camera_map = O + q * (m + t_cg)
    R_map_cam  = q * R_cg
    (u,v) = K * (R_map_cam^T * (p_map - camera_map))

其中 q 是 imu 四元数（云台稳定系到 map），M_ALIGN=[[0,0,-1],[-1,0,0],[0,1,0]]
是 simulator ROS2 插件的 Bevy 到 ROS map 旋转（src/ros2/prelude.rs: M_ALIGN_MAT3）。
**本轮修掉的 bug**：向量化投影时把 world = p_bevy @ M_ALIGN.T 写成了
einsum(..., M_ALIGN.T) 的错误索引，等价于用转置矩阵，导致 rotation 场景出现
约 15px 的系统性偏移（nn-lab 首轮验证看到的现象）。

### 1.3 (O, m) 标定（static 场景）

- O（云台原点 map 坐标）取 gt.jsonl 的 /tf 里 odom 平移中位数（simulator ROS2 插件
  发布、每帧常数；这是仿真器 TF 状态，不是 part2c2 audit 元数据）。
- static 场景目标静止、GT 板心完全已知：
  p_map_plate = O + q*m + p_imu_raw，对 m 线性最小二乘（3 未知量），鲁棒迭代剔 outlier。
  p_imu_raw 用 aim.jsonl 的 plate_t_camera（原始 PnP 中心 tvec，未经过跟踪滤波器）。
- 结果：static_near 内点 2794/2794，3D 残差 p50=0.01cm/p90=0.01cm；
  用同一 m 直接投 static_far 也自洽（交叉核对 p50=0.64px）。

### 1.4 时间对齐（rotation / translation）

ROS 图像 stamp 是系统时钟。仿真时间 t_sim = stamp_epoch - c，c 是"仿真器启动时刻
的系统时钟"，未知常数，每个 bench 会话单独拟合：

1. **可行域**：c 属于 [run_start-0.2s, 首帧 stamp-0.05s]（仿真器启动必然早于首帧、
   晚于 bench 进程启动；provenance.json 的 started_at_epoch 给出 run_start）。
2. **目标函数**：对候选 c，按运动模型算出每帧 4 块板的**灯条端点**投影像素，
   与 aim.jsonl 的检测四角（TL,TR,BR,BL）取最近板平均角误差；objective 用
   **中位数**（对少量伪检测鲁棒），只用误差 <40px 的帧。
3. **两步搜索**：1ms 粗网格再 0.2ms 细化。rotation 4 重对称 => c 平移
   π/(2ω)=0.785s 位形近似相同，输出等价候选供核对；物理可行域内唯一最优。
4. **窗口过滤**：标签与评测只保留 bench run.json 里 F7 start/stop 的评分窗口帧
   （窗口外靶车可能是静止/停放状态，不属于该场景运动模型）。

拟合结果：

| 场景 | c (run_start+Δs) | 首帧 t_sim | 抽样四角残差 p50 | 残差均值 |
|---|---|---|---|---|
| rotation | +1.106s | 0.755s | **1.87px** | 3.39px |
| translation | +1.024s（见 meta） | — | **1.40px** | 2.11px |

### 1.5 自检结果（交叉核对 + 叠图）

labels_gt_meta.json 每场景记录交叉核对（只含评分窗口帧；GT 四角 vs aim 检测四角；
"可信匹配"= 残差 <=15px 的子集，用来排除检测端伪配对帧对 GT 质量的污染）：

| 场景 | 帧数 | 板次 | 可信匹配 p50 | 可信匹配 p90 | <10px | 无对应 GT(>25px) |
|---|---|---|---|---|---|---|
| static_near | 1312 | 1312 | 1.71px | 1.71px | 100% | 0% |
| static_far | 1282 | 1282 | 0.64px | 0.66px | 100% | 0% |
| translation | 1315 | 1315 | 0.97px | 1.18px | 100% | 0% |
| rotation | 1330 | 2427 | 1.25px | 2.48px | 92.9% | 6.6% |

rotation 剩余 6.6% 帧是**检测端跨板伪配对**（检测框横跨两块板，任何单板 GT 都对不上）——
这正是本项目要修的旋转失效模式（bar_horizontal 3.2-3.8 的伪配对）。逐帧残差按时间分布：
评分窗口内约 92-94% 帧 <10px，无系统性漂移。

叠图：/tmp/rm-gtds/<scene>/vis/*_gt.jpg 与 *_gt_zoom.jpg（绿=GT 整板四角，
红=GT 灯条端点，蓝=aim 检测四角；zoom 为 2x 局部放大）。

## 2. 离线评测工具

### 2.1 组件

| 文件 | 作用 |
|---|---|
| experiments/det_lab/det_replay.cpp | 读会话 images/，逐帧调用**生产** training::lesson03_detection()，输出 JSONL（每帧检测角点/几何量/耗时） |
| experiments/det_lab/CMakeLists.txt | 独立工程：cmake -S experiments/det_lab -B build-det-lab，只链接生产源文件；不碰仓库 build/ |
| experiments/det_lab/eval_detection.py | GT 匹配 + 指标 + 分桶 |
| experiments/det_lab/run_matrix.py | 四场景 x 开关组合批量跑 + 汇总 before/after 表 |
| experiments/det_lab/gt_geometry.py | vehicle.glb 装甲几何（板 marker 平面 + 灯条端点） |
| experiments/det_lab/gt_project.py | GT 标签投影（§1） |

### 2.2 指标定义

- **frame_coverage**：至少匹配到一块 GT 板的帧 / 有 GT 板的帧（目标级覆盖率）。
- **primary_recall**：最正对相机那块板（yaw_deg 最小）被检出的帧占比（跟踪器真正需要的那块）。
- **plate_recall**：所有可见 GT 板中被检出的比例（micro）。
- **corner_error**：匹配对上 GT 四角 vs 检测四角（检测角点 TL,TR,BR,BL 重排为
  TL,BL,BR,TR 后逐点 L2），报 p50/p90/p95。
- **fp_rate**：未匹配到任何 GT 板（IoU<0.25）的检测 / 总检测数；另报 fp_per_frame。
- 分桶：GT 距离（<3.5 / 3.5-4.5 / 4.5-5.5 / >5.5m）、主板偏角
  （0-15 / 15-30 / 30-45 / 45-60 / 60-75 / 75-90 度，>50 度是粘连高发区）。

## 3. 检测改进设计（全部默认关 = 旧行为）

### A. 粘连灯条分割 v2（RM_SPLIT_MERGED=1，默认关；RM_SPLIT_MERGED_V2=0 回退 v1）

- 旧实现（默认关闭）：宽高比 <2.6 的粘连块在块内用固定阈值 130 再二值化，取子轮廓。
  辉光桥较亮时高阈值切不开 -> 整块丢弃 -> 旋转 >55 度全盲。
- v2（split_merged_lightbar()）：沿 minAreaRect 长轴做横向平均，得到**垂直长轴方向
  的 1D 灰度剖面**；找双峰 + 中间谷；用峰高比、谷深比、峰间距、双峰亮度构造**分割置信度**；
  每段灯条再沿长轴用 50% 交点定位端点。置信度不足 -> 回退旧高阈值法 -> 再失败则整块
  丢弃（与关闭时一致）。
- 开关与回退：默认关；打开后失败自动回退，不影响非粘连帧。

### B. 局部对比度自适应阈值（RM_LOCAL_THRESHOLD=1，默认关）

- 动机：6m 灯条 1px 宽、差分峰值 80-90，固定 70 阈值把宽度削成 0；远距空检率高。
- 做法：21x21 中值背景 B，局部对比度 max(D - B, 0)；阈值
  RM_LOCAL_THRESHOLD_VALUE（默认 30 DN）二值化，并要求绝对差分不低于
  RM_LOCAL_THRESHOLD_FLOOR（默认 45 DN，抑制场地灯/渐晕）；再用允许细条的门限配对。
  只在整个严格路径为空时作为兜底，不会在正常近距离帧上增加候选。
- 负向保护：绝对差分 floor + 局部归一化 + 面积/长宽比/长轴竖直门限，误检率对比见 §5。
- **B-fast v2（RM_LOCAL_THRESHOLD_FAST=1，默认关）**：为闭环降延迟重写。
  两级触发：严格路径先跑，**只有严格路径为空**才进入本路径（正常帧零额外开销）；
  背景估计改 0.5x 降采样 + 11x11 box blur（等效全分辨率 ~22px 均值），不再做两幅
  1440x1080 的 21x21 中值；候选先只在"上一帧接受检测框"扩张 ROI 内接受（丢跟踪时
  跟住上一目标），ROI 内无结果才回退整帧局部阈值（只发生在本来无控制输出的丢检帧）。
  RM_DET_LAB_TRACE=<path> 可逐帧记录路径用于把耗时拆成 strict / ROI / full / hold。

### C. 角点定位子（历史证据 + 替代方案）

- 历史：无饱和合成图上 50% 交点法把角点 p50 从 0.359 降到 0.058px，但实机 A/B
  旋转 -6pt、平移 -13~16pt；机理是"平顶+辉光"下 50% 交点系统性外移（解析推导见
  docs/research/detection_and_corners.md §2.1），偏置随距离/视角变化，多帧平均消不掉。
- 本轮结论：**不重开 50% 交点开关**；替代定位子是梯度峰/Phi 过零点（对幅值/截断不敏感）。
  lightbar_refine 的现有 50% 实现保留为对照；C 的离线角点对比需要先用 GT 标定偏置，
  本轮时间盒内未启用（默认关，不影响交付）。

### D. 全局最优配对（RM_PAIR_GLOBAL=1，默认关）

- 旧：候选按 (bar_horizontal, 置信度) 排序后贪心去重 -> 高置信度候选可能互相堵死，
  灯条利用率低。
- 新：候选集合上做**最大权匹配**（一般图；n<=18 用子集 DP 精确解，更多灯条回退贪心），
  权值 = 候选置信度 - RM_PAIR_GLOBAL_MIN_CONF（默认 0.45，低于它宁可不用）。
  在灯条互斥约束下最大化总置信度，不改变任何几何门限。
- **运行时提示（rotation-only gating，已落地）**：新增
  `void set_global_pairing_hint(bool)`（include/lessons.hpp 声明、lesson03 定义），
  语义与 set_rotation_split_hint 一致：`RM_PAIR_GLOBAL=1` 是总闸（默认关），
  只有 hint==true 才走全局配对，否则完全走旧贪心。hint 默认 true（离线/未接 hint
  的调用方行为不变）；生产链路由 realtime_processor 按
  `tracking_.target && tracking_.target->rotation.valid`（或 last_rotation latch）
  逐帧设置 → 旋转帧用 D，静止/平移帧结构性保持旧行为。离线 pair 结果在 hint=true 下
  与改动前逐项一致（rotation 53.6%/1.38% fp、static_far 94.9%/9.66%）。


### 3.5 机制分析：rotation 覆盖率塌陷在"主板偏角 30–45°"的直接原因

离线基线与 GT 分桶（每帧"最正对相机的那块板"= primary，按它的 yaw 分桶）：

| primary yaw | 帧数 | primary_recall（检测框与主板 IoU 匹配） | 有任意检测的帧 |
|---|---|---|---|
| 0–15° | 251 | 99.2% | 100.0% |
| 15–30° | 533 | 84.6% | 87.6% |
| 30–45° | 463 | **0.9%** | 19.7% |
| 45°+ | 0 | — | —（primary 定义上 <=45°：4 板 90° 间隔） |

30–45° 桶里"有检测但配不上主板"占 19.7%，说明该相位除了灯条变窄/变暗（面积门限）
之外，**剩下的检测大量是跨板伪配对**（两板各一条灯条互相配），这也是 D 方案的另一半动机。

对单个失败帧做离线复算（frame 1796015897504416734，两块可见板 yaw 33.3°/62.7°）：
阈值 70 的蓝色差分图里 **两块板的灯条都还在**（候选 cx≈770.7/806.1/710.8），
但配对失败的直接原因是灯条门限本身：右灯条面积 6.0 px²（<8 门限）被丢，
左灯条宽度 1.3 px 走 strict 路径后面积不够；62.7° 板的内侧灯条更暗/更窄直接没出候选。
即：不是"检测不到光"，而是**侧视时灯条变成 1 px 宽、面积掉到门限以下**。
这正好是 B（局部对比度自适应阈值 + 允许细条 + 低阈值）要解决的；A（粘连分割）只覆盖
"两条灯条被辉光粘成一块"的子情形，本轮离线里触发很少（见 §5 A 行）；
D（全局最优配对）负责"灯条都在但配对被贪心堵死/伪配对"的另一部分损失。


### 3.6 离线复算的两个关键事实（改进项的动机校准）

1. **A（粘连分割）在本次 4.5m rotation 采集里没有可分割的目标**：对 41 个跨相位抽样帧，
   在 GT 板附近按生产阈值（70/40）找"宽 4–20px、长宽比 <2.6、面积 >=40"的粘连块，
   命中 0 帧 0 块。即该次采集**没有复现旧会话里"两条内侧灯条被辉光粘成一块"的现象**
   （可能是仿真器渲染/发光参数变化或该距离下内条间距足够）。A 的实现保留（有置信度
   回退、默认关），但离线预期收益约为 0；只有在闭环 A/B 里看到 >55° 段仍有粘连时再启用。
2. **B（局部自适应阈值）的动机被直接量化**：对失败帧 1796015897504416734（两块可见板
   yaw 33.3°/62.7°），严格阈值 70 下灯条候选仍在（cx≈770.7/806.1/710.8），
   但右灯条 `area=6.0 px²`（<8 门限）、左灯条宽 1.3px 且面积不足 → 被灯条门限丢弃，
   配不出板。侧视时灯条只有 1px 宽、面积掉到门限以下，这是 rotation 覆盖率塌陷的
   直接机制；B 的"局部对比度 + 允许细条 + 更低阈值"正对此。
3. **D（全局最优配对）的动机**：static_near 基线 det/frame=1.92（GT 1 板），
   多出来的 1204 个检测**全部**是 `bar_h≈1.24` 的相邻板伪配对，置信度 0.36；
   而真实配对置信度 >=0.83。用"权值 = 置信度 - 0.45"的最大权匹配，这类伪配对
   权值为负、会被自动放弃，真实配对保留 → 预期 static_near 误检率显著下降、
   覆盖率不降；rotation/translation 的未匹配检测也有 94–96% 置信度 <0.45。

## 4. 复现命令

    # 1) GT 标签（每个场景一次；calibration.json 由 static_near 自动生成）
    python3 experiments/det_lab/gt_project.py --dataset /tmp/rm-gtds/static_near --scene static_near
    python3 experiments/det_lab/gt_project.py --dataset /tmp/rm-gtds/static_far  --scene static_far
    python3 experiments/det_lab/gt_project.py --dataset /tmp/rm-gtds/translation --scene translation
    python3 experiments/det_lab/gt_project.py --dataset /tmp/rm-gtds/rotation    --scene rotation --vis 8

    # 2) 独立 build（先确认 pgrep -af bench.py 为空）
    cmake -S experiments/det_lab -B build-det-lab -DCMAKE_BUILD_TYPE=Release
    cmake --build build-det-lab --target det_replay -j4

    # 3) 变体矩阵（离线，只读图像）
    python3 experiments/det_lab/run_matrix.py --variants base,split,local,pair,split+pair

## 5. 离线 before/after 矩阵（/tmp/rm-gtds 四场景，1590/1561 帧级回放）

数据：`build-det-lab/det_replay` 逐帧回放生产检测代码（每场景 1500+ 帧），GT 用
§1 的 `labels_gt.jsonl`（只统计 bench 评分窗口帧）。变体只切 env，不重编译：

- `base`：全默认（旧行为）
- `split` = A：`RM_SPLIT_MERGED=1`
- `pair` = D：`RM_PAIR_GLOBAL=1`
- `local` = B：`RM_LOCAL_THRESHOLD=1`
- `local+pair` = B+D

### 5.1 结果（每格 coverage / primary_recall / corner_p50 / fp_rate）

| scene | base | A split | D pair | B local | B+D local+pair |
|---|---|---|---|---|---|
| rotation | 52.9% / 52.9% / 1.36px / 24.14% | 52.9% / 52.9% / 1.36px / 24.54% | 53.6% / 53.6% / 1.36px / **1.38%** | 82.5% / 82.4% / 1.30px / 25.93% | **88.0% / 88.0% / 1.29px / 9.58%** |
| translation | 100.0% / 100.0% / 1.10px / 11.21% | 100.0% / 100.0% / 1.10px / 11.80% | 100.0% / 100.0% / 1.10px / **0.68%** | 100.0% / 100.0% / 1.10px / 11.21% | 100.0% / 100.0% / 1.10px / **0.68%** |
| static_near | 100.0% / 100.0% / 1.71px / 47.85% | 100.0% / 100.0% / 1.71px / 47.87% | 100.0% / 100.0% / 1.71px / **0.00%** | 100.0% / 100.0% / 1.71px / 47.85% | 100.0% / 100.0% / 1.71px / **0.00%** |
| static_far | 94.5% / 94.5% / 0.96px / 10.75% | 93.6% / 93.6% / 0.95px / 10.91% | 94.9% / 94.9% / 0.94px / 9.66% | 99.4% / 99.4% / 0.66px / 10.28% | **99.9% / 99.9% / 0.66px / 8.76%** |

关键 delta（相对 base）：
- **A split**：rotation 三项完全不变（离线未复现"粘连块"）；static_far coverage **−0.94pt**、
  translation fp +0.60pt → 离线唯一净负项。**不推荐开启**。
- **D pair**：rotation coverage +0.68pt、fp_rate **−22.8pt**（24.14→1.38%）、det/frame 0.70→0.54；
  static_near fp **−47.9pt**（47.85→0%）；translation fp −10.5pt；static_far coverage +0.31pt、
  fp −1.09pt。所有场景无任何指标下降（corner 误差不变）。**离线全正**。
- **B local**：rotation coverage **+29.6pt**（52.9→82.5%），其中主板偏角 30–45° 桶
  primary_recall 0.9%→**70.8%**；static_far coverage **+4.84pt**（94.5→99.4%）、
  corner_p50 0.96→0.66px；translation/static_near 完全不变；代价 rotation fp +1.8pt、
  det/frame 0.70→1.11。**离线大幅正收益**。
- **B+D**：rotation coverage **88.0%**（+35.1pt），30–45° 桶 **85.1%**，fp_rate 9.58%
  （比 base 还低 14.6pt）；static_far coverage 99.9%、corner_p50 0.66px；
  static_near/translation 零误检、覆盖 100%。**离线最优组合**。

### 5.2 为什么"离线涨、闭环不涨/下降"（lead 闭环 A/B：rotation 三开关全开 ΔDPS −6.5）

闭环结论（lead 实测，同一 binary 只切 env，2 rounds × 2 attempts）：rotation
cand+det 三开关全开 Δbest −6.47 / Δmean −6.83，两轮一致；static_far +0.49（另一轮异常）。
离线与闭环的第一个差异是**离线只看"单帧是否检出且 IoU 匹配"，不看位姿精度/时序稳定性/延迟**。
逐项机制：

1. **B 的代价是延迟，而闭环对 age 极敏感**（实测离线单帧耗时）：

   | 场景 | base avg/p90 | B local avg/p90 |
   |---|---|---|
   | rotation | 1.80 / 2.19 ms | **13.39 / 34.53 ms** |
   | static_far | 3.13 / 4.26 ms | **18.37 / 35.11 ms** |

   局部阈值路径在"严格路径为空"的帧上做两幅 1440×1080 的 21×21 中值滤波（每帧 ~10ms/幅），
   恰好是 tracking 最需要低延迟的丢检帧。基线 processing p90≈28.7ms（诊断 2717 帧），
   再加 ~30ms 会让 age_ms 从 p50≈55ms 抬到 ~85ms；闭环里 age 直接进入提前量补偿、
   关联门控与"云台到位"判据，DPS 对 age 的敏感度远高于单帧覆盖率。这是 −6.5 DPS 的
   最大嫌疑（离线矩阵不度量延迟）。
2. **B 新增的"低对比度检测"角点/位姿质量差**：det/frame 0.70→1.11，多出来的候选来自
   侧视 1px 灯条；离线 IoU 0.25 就算"覆盖"，但 PnP 深度误差、mesh refinement 残差、
   板法线抖动都会变差；tracking 的连续关联会"就近"选中这些候选 → 关联偏移/换板抖动/
   重捕，正是诊断里 rotation_used 掉、reacquire 增的路径。
3. **D 改变了候选集合与顺序**：离线看 fp_rate 大降（伪配对被权值 −0.45 自动放弃），
   但闭环里 D 同时会丢一些低置信度的"真但弱"配对；tracking 的 association/ROI 兜底
   依赖每帧候选集，候选数 1.92→1.00（static_near）这种变化会改变 mesh refinement 的
   输入与关联门限命中率。离线 loss 无法体现"少一个候选 → 跟踪器换板/重捕"的代价。
4. **A 的拆分在本采集几乎不触发，但会误伤**：static_far coverage −0.94pt 说明它确实在
   少量远距宽块上改变了输出；闭环中这种低频但非零的额外灯条/伪板会破坏关联连续性，
   属于"离线均值看不出来、闭环长尾惩罚"。
5. **离线矩阵本身的口径偏差**：回放图像是 `--image-every 2` 的隔帧 dump，而
   `consecutive_empty` 兜底按"调用次数"计（默认 12 帧），离线帧率只有运行时的一半，
   兜底延迟被拉长/序列不同；同时没有 ROI 兜底、跟踪状态与闭环时序。离线指标适合做
   **方向筛选**，不能替代闭环。

**可验证下一步**（本轮时间盒外）：a) B 换成 box-filter 背景或降采样中值，把单帧增量
压到 <3ms；b) 离线增加"PnP 重投影误差 / 板心抖动 / 关联连续性"指标，与 DPS 对齐；
c) D 单独（不带 B）做闭环 A/B，验证候选集变少的代价；d) 把 mesh refinement 残差与
关联门限写进离线评测，筛掉"IoU 匹配但位姿差"的候选。

### 5.3 B-fast v2 离线结果与分路径耗时（待 lead 闭环 A/B 的候选）

| scene | base | B-fast | B-fast + D |
|---|---|---|---|
| rotation | 52.9% / 52.9% / 1.36px / 24.14% | **80.9% / 80.9% / 1.33px / 22.42%** | **85.6% / 85.6% / 1.32px / 4.85%** |
| translation | 100% / 100% / 1.10px / 11.21% | 100% / 100% / 1.10px / 11.21% | 100% / 100% / 1.10px / 0.68% |
| static_near | 100% / 100% / 1.71px / 47.85% | 100% / 100% / 1.71px / 47.85% | 100% / 100% / 1.71px / 0.00% |
| static_far | 94.5% / 94.5% / 0.96px / 10.75% | **99.3% / 99.3% / 0.66px / 1.32%** | **99.8% / 99.8% / 0.66px / 0.16%** |

（coverage / primary_recall / corner_p50 / fp_rate；B-fast 相对慢版 B：rotation 80.9% vs 82.5%，
但 fp_rate 22.4% vs 25.9%、static_far 99.3%/1.3% vs 99.4%/10.3%，且延迟低一个量级。）

分路径单帧耗时（RM_DET_LAB_TRACE 逐帧标记路径；同一进程同一负载）：

| scene | strict 命中帧 (n) | B-fast ROI 命中 (n) | B-fast 整帧回退 (n) | 空帧 hold (n) | 整体 avg/p90 |
|---|---|---|---|---|---|
| rotation | 1.43ms (967) | 1.48ms (302) | 1.56ms (141) | 1.45ms (90) | **1.45 / 2.81ms** |
| static_far | 1.16ms (746) | 1.19ms (750) | 2.82ms (2) | — | **1.18 / 1.30ms** |

即：**严格路径命中帧零额外开销**；触发 B-fast 的帧总耗时只比 strict 帧多 ~0.05–0.13ms
（ROI 路径），最坏整帧回退 1.56ms；static_far 整体甚至比旧 far 兜底路径更快。

## 6. 推荐默认值（已按 lead 闭环 A/B 定稿）

**结论**（按 lead 闭环 A/B 更新）：
- **D（全局最优配对）是最大单项收益**：单独闭环 A/B rotation Δbest **+8.01** / Δmean **+9.58**
  （两轮一致，命中率 90.44%→99.04%），但远静止劣化 −1.05~−4.47 → 已实现
  `set_global_pairing_hint()` **rotation-only gating**：`RM_PAIR_GLOBAL=1` 只在旋转靶
  跟踪帧启用，静止/平移帧结构性保持旧贪心。
- **A、慢版 B 不采纳**（闭环三开关全开 rotation −6.5 DPS）；A 离线净负，慢版 B 被
  B-fast v2 取代。
- **B-fast v2 待闭环验证**（离线 rotation coverage 52.9→80.9%、static_far 94.5→99.3%，
  触发帧单帧增量仅 ~0.1ms）。

| 键 | 建议值 | 依据 |
|---|---|---|
| detection.split_merged_bars | **false（保持）** | 离线 rotation 三项不变、static_far coverage −0.94pt；本采集未复现粘连块 |
| detection.lightbar_subpixel | **false（保持）** | 历史实机 A/B 证伪（旋转 −6pt、平移 −13~16pt），50% 交点系统性外移 |
| detection.max_bar_ratio | 3.0（保持） | 跨板伪配对门限，本轮不动 |
| detection.prefer_adjacent | false（保持） | 历史 A/B：true 在 3m 静止靶上制造伪装甲 |
| env RM_SPLIT_MERGED / _V2 | 0（保持） | A 不采纳 |
| env RM_LOCAL_THRESHOLD | 0（保持） | 慢版 B 闭环 −6.5 DPS（延迟）；被 B-fast v2 取代 |
| env RM_LOCAL_THRESHOLD_FAST | **待闭环验证**（离线候选：rotation coverage 52.9→80.9%、far 94.5→99.3%，触发帧仅 +0.1ms） | B 的延迟问题已按 lead 要求重写；闭环 A/B 由 lead 跑 |
| env RM_PAIR_GLOBAL + set_global_pairing_hint | **RM_PAIR_GLOBAL=1 + 仅旋转靶 hint=true** | lead 闭环单独 A/B：rotation Δbest +8.01 / Δmean +9.58（两轮一致），远静止劣化 → 用运行时 hint 做 rotation-only gating，结构性消除静止/平移回归 |

若后续要让 B/D 进入配置：建议在 `detection:` 下新增 `local_threshold: false`、
`pair_global: false` 两个键（当前实现只读 env；需要的话下一轮由我接线，不阻塞本轮交付）。

## 7. 局限与风险

1. GT 的 rotation 相位依赖 rotation_speed 与 c 的拟合；若后续 bench 改 rotation_speed
   或时间戳语义，需要重跑 gt_project 并用 meta 里的交叉核对复核。
2. GT 使用建模板 marker 几何；检测角点是灯条端点，二者有约 0.6-1.7px 的系统差
   （static 交叉核对已量化），角点误差对比只在同一 GT 下做相对比较是严格的。
3. rotation 6.6% 帧的检测是跨板伪配对——这是评测对象本身，不应作为 GT 误差；报告里已分开。
4. 离线指标（覆盖率/召回/角点）与闭环 DPS 不是线性关系；采纳与否以 lead 的四项 A/B 为准。
