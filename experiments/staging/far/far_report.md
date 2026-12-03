# 远距离静止靶（20 分项）：OpenCV 检测 / PnP / 火控距离鲁棒性报告

- 作者：far（Agent Teams 成员），2026-11-24
- 工作副本：`/home/minsu/RM/work-far`（主仓库只读）；仿真：Daedalus（Rust/Bevy），闭环计分面板口径
- 数据全部来自同一套仿真器/计分协议；GT 仅用于**离线**评估（`experiments/analyze_run.py`），在线控制不使用真值
- 交付物：`configs/simulation.yaml`（c2g 标定修正）、`lessons/lesson03_detection.cpp.far.patch`（远距离检测回退，证据保留；主线已手工合并为“连续 6 帧严格检测为空才触发”版本）、本报告、`SHA256SUMS`

## 0. 结论摘要

1. **远距离静止靶失败的主因不是检测/跟踪/门控，而是相机外参标定缺项**：`configs/simulation.yaml` 原值 `t_camera2gimbal: [0,0,0]` 让 `Target.position` 实际是“相对相机”而非“相对瞄准/出膛原点”。lesson05 的弹道解算从错误原点出发，**全距离系统性低瞄约 1°**。3 m 时命中框容差刚好扛住（100%），4.5 m 起子弹打在靶前教室课桌台面上：**4.5 m 静止 178 发 0 中 / 179 发 1 中**。
2. 修正为“相机 − 枪口”外参 `t_camera2gimbal = [-0.0393, 0.0002, 0.0930]` 后，4.5 m 静止 **133/133 = 100%（DPS 87.9，off_target=0）**；GT 位置偏置 z 从 −14.6 cm 收敛到 −4.9 cm，pitch 指令误差中位数从 −0.93° 收敛到 +0.42°。
3. 6 m 处**检测先失效**（灯条 1 px 宽，严格阈值下 `contourArea=0`、`minAreaRect` 零宽、长宽比发散，被 3 个独立门限同时丢弃，1399/1399 帧 detections=0、0 发射）。加入“严格门限无结果时的远距离回退（阈值 40 + 细条几何）”后 6 m 静止 **79/107 = 73.8%（DPS 39.2）与 67/107 = 62.6%（DPS 33.3）**，off_target=0；剩余误差来自 1 px 灯条的 PnP 角点量化抖动（见 §5、§7）。
4. 回归：3 m 静止 **100%/100%（179/179、178/178）**；3 m 平移 **94.38%/94.30%（DPS 75.0/74.0）**，不低于冻结基线（92.77/91.46 与 92.90/93.29）；3 m 旋转 46.38%/52.50%，不劣于冻结基线（42.31/48.05、43.37/45.24）。off_target 全程 0。
5. **重要口径**：GT 的 `armor_*_CENTER` 与真实碰撞板面中心存在 **6–8 cm 系统差**（本场景实测：3 m 命中点比 CENTER 低约 7–8 cm；命中区半径约 6–7 cm），因此 GT 绝对偏置只能作**趋势参考**，命中与否以计分面板为准。

## 1. 基线与失败主因（before）

### 1.1 数字（冻结基线：原始代码 + 原始 configs/simulation.yaml）

| 距离/场景 | 来源 | shots | hits | acc% | DPS | off | 跟踪/控制 | 弹着分类 |
|---|---|---|---|---|---|---|---|---|
| 4.5 m 静止 #1 | `/tmp/runs/far_base_45m`（20 s） | 178 | 0 | 0.00 | 0.00 | 0 | TRACKING 100%，control/shoot_request 100%，can_fire 100% | Environment 179（课桌台面，撞击点 y=−0.098 平面、x≈−7.2） |
| 4.5 m 静止 #2 | 同上 | 179 | 1 | 0.56 | 0.50 | 0 | TRACKING 100%，control 100%，can_fire 74.9%（measured_pitch_lag 拒绝） | Environment 168 / Body 4 / Armor 1 |
| 6 m 静止（检测基线） | `/tmp/runs/far_t_B60`（15 s，旧检测、c2g 配置亦 0 检出） | 0 | 0 | 0 | 0 | 0 | detections 0（1399/1399 帧），control 0% | 无发射 |
| 3 m 静止 | 冻结基线 `baselines/20261124_2001/3m_a|b`（infra，--images） | 178/178、180/180 | 178/180 | 100 | 88.41/89.41 | 0 | TRACKING 100% | Armor 全部 |
| 3 m 平移 | 同上 | 166/164、169/164 | 154/150、157/153 | 92.77/91.46、92.90/93.29 | 76.50/74.50、77.97/76.05 | 0 | control 100% | 近失为主 |
| 3 m 旋转 | 同上 | 78/77、83/84 | 33/37、36/38 | 42.31/48.05、43.37/45.24 | 16.41/18.38、17.88/18.87 | 0 | control ~50% | QueryFailure 占大头 |

4.5 m 基线的时延/检测分布：proc p50/p90 19.2/21.3 ms、18.9/20.2 ms；结果年龄 p50/p90 60.4/71.0、59.7/67.7 ms；detections 均值 1.00/1.04；overwritten 约 19%。

### 1.2 根因链（逐环节排除）

1. **不是检测丢失**：4.5 m detections 均值 1.00（每帧 1 块板），严格阈值下灯条 AABB 角点 41×15 px（小板 0.126 m@4.18 m 理论 39 px，吻合）。
2. **不是关联/跟踪/门控**：TRACKING 100%，control 100%，shoot_request 100%；can_fire 首次 100%。179 发全部实际发射。
3. **是弹道弹着点**：179/179 发命中 Environment（课桌台面），撞击点集中 (x≈−7.2, y=−0.098)，在靶前 0.5 m。
4. **是瞄准原点错误**：GT 离线关联显示 aim 报告位置相对最近装甲 CENTER 的偏置 y=+10.6 cm（深度偏短）、z=−14.6 cm（偏低），指令 pitch 误差中位数 −0.93°。相机在云台系中比枪口高 ~9.3 cm、后 ~4.0 cm，而 `t_camera2gimbal=[0,0,0]` 使 `Target.position` 相对**相机**；lesson05 又以该位置为弹道原点 → 系统性低瞄。3 m 时靶前无课桌且命中框有余量（命中点比 CENTER 低 7–8 cm 仍判 Armor），4.5 m 起被台面挡住。

## 2. 改动 1：`t_camera2gimbal` 标定修正（主修复）

### 2.1 数值与来源（离线标定；只做静态外参，不进入在线控制）

| 量 | 数值（云台稳定系，x 前 y 左 z 上） | 来源与统计 |
|---|---|---|
| 相机位置 C | (−0.02858, 0.00202, 0.20331) | `/tf` 的 `gimbal_link→camera_link` 平移 6503 帧均值 (0.05986, 0.00202, 0.19625)，乘固定 25° 安装旋转 K=R_y(−25°)=[[0.90631,0,−0.42262],[0,1,0],[0.42262,0,0.90631]]；分量 std ≈ 1 mm（4 个 run 一致） |
| 枪口位置 M | (0.0107, 0.0018, 0.1103) | 4 个 run 共 847 条 `hits.jsonl` launch 记录反推 M = Qgᵀ(origin_map − odom_map)，run 间差 < 1 mm；与主线 /tf muzzle 值 (0.011,0.002,0.110) 一致 |
| **交付值 t = C − M** | **(−0.0393, 0.0002, 0.0930)** | 含义：让 lesson04 输出“目标相对子弹出膛点”，与 lesson05 弹道原点一致（yaw/pitch 仍是世界系角） |

坐标系说明：C、M 均在**云台稳定系**（`VisionRecvData` 的 yaw/pitch/roll 定义、C++ 中 `imu_q` 作用的那一系）；`/tf` 中 camera_link 的平移是 **gimbal_link 系**（已含 25° 安装与 90° 光学轴旋转），不能直接填，必须先乘 K。注意 25° 安装仰角正是“指令 pitch ↔ 弹丸出射仰角”的固定换算，因此 t 只影响原点、不改变角度约定。

### 2.2 单变量 A/B（4.5 m 静止，15 s×1 attempt，其余完全不变）

| 方案 | t_camera2gimbal | shots | hits | acc% | DPS | off | 弹着分类 | GT 偏置 x/y/z (cm) | pitch 误差中位 |
|---|---|---|---|---|---|---|---|---|---|
| A：原点=相机位置 | (−0.0286, 0.0020, 0.2033) | 131 | 0 | 0.00 | 0.00 | 0 | Body=132（打在车体，未上板） | +0.2/+5.0/+4.6 | +1.78° |
| **B：原点=枪口（采用）** | (−0.0394, 0.0002, 0.0930) | 133 | **133** | **100.00** | **87.88** | 0 | Armor=133 | +0.1/+9.4/−4.9 | +0.42° |

→ A 证明“相机位置”仍不够（残留枪口 ~11 cm 偏移），B 采用。B 的值与最终交付值差 < 0.2 mm（测试值取 5 位小数）。

### 2.3 GT 偏置变化（同场景 4.5 m，离线评估，仅趋势参考）

| 指标 | 修正前 | 修正后 |
|---|---|---|
| arm 报告位置 − 最近 GT CENTER：z 偏置 | −14.6 cm | −4.9 cm |
| 同上前向（深度）偏置 | +10.6 cm | +9.4 cm |
| pitch 指令误差中位数 | −0.93° | +0.42° |
| 弹着分类 | Environment 179 | Armor 133 |

## 3. 改动 2：远距离检测回退（6 m 必需，≤4.5 m 不触发）

### 3.1 6 m 检测失效的单帧/离线证据

- 6 m 时装甲板约 29×13 px，发光灯条只有 **1 px 宽 × 9–13 px 高**；`B−R` 峰值 80–90，严格阈值（差>70）二值化后为 1 px 宽细线：
  - `cv::contourArea(contour) = 0.0`（1 px 宽折线多边形面积≈0）→ 被 `area<8` 丢弃；
  - `cv::minAreaRect` 退化为 (8.0, 0.0) → 被 `width<1.0` 丢弃；
  - 长宽比 = 8/0 = ∞ → 被 `ratio>35` 丢弃。
- 实测该 run 1399/1399 帧 `detections=0`，0 发射（`/tmp/runs/far_t_B60`）；离线复现同一帧：严格阈值下 0 候选，阈值 40 + bbox 短边兜底后正确检出目标板 30×13 px（小板，位置 (720,590)）。
- 结论一句话：**6 m 的“0 发射”是检测几何门限对 1 px 灯条的量化失效，不是跟踪/火控**；而修好检测后 6 m 的残余误差是 PnP 角点量化（见 §5/§7），不是检测丢失。

### 3.2 改动内容（`lessons/lesson03_detection.cpp`，见 `.far.patch`）

1. `pair_light_masks` 增加 `allow_thin_bars` 参数：面积门限改为 `max(contourArea, 长×宽)`；细条模式下若 `minAreaRect` 零宽，用轮廓 bbox 短边兜底宽度。默认行为不变。
2. `detect_opencv`：严格阈值（70）无结果时，用阈值 40 + 细条几何二次检测；有结果则维持原路径。**≤4.5 m 严格路径始终有检出，因此 3 m/4.5 m 行为不变**（4.5 m 前后 detections 均 1.0；3 m 静止 100% 复测不变）。
3. 说明：主线最终合并为“连续 6 帧严格检测为空才触发”的门控版本（保护旋转场景耗时），本 patch 作为触发条件更简单的原始证据保留，最终以主线为准。

### 3.3 6 m 结果（after，2 attempts×20 s）

| # | shots | hits | acc% | DPS | off | control% | det均值 | can_fire% | 弹着分类 | GT 偏置 x/y/z cm | pitch 误差中位/p90 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 107 | 79 | 73.83 | 39.24 | 0 | 90.1 | 1.32 | 32.4 | Armor 76 / Body 27 / Env 3 | 0.0/+14.7/−5.0 | 0.16°/1.46° |
| 2 | 107 | 67 | 62.62 | 33.28 | 0 | 91.0 | 1.33 | 31.5 | Armor 68 / Body 37 / Env 2 | 0.0/+14.8/−5.1 | 0.20°/1.27° |

proc p50/p90 18.4/19.6 ms；结果年龄 p50/p90 58.8/66.1、59.0/66.2 ms；TEMP_LOST 9.9%/9.0%（短时丢检+重捕）。

## 4. 对照总表（before/after）

- before：冻结基线二进制（sha256 前缀 c2d1d7a0，原始 `configs/simulation.yaml`）；3 m 三场景取 infra `baselines/20261124_2001`（含 --images，协议同 bench）
- after：本副本二进制（c2g + 远距离检测回退；≤4.5 m 回退不触发），`t_camera2gimbal=(-0.0393,0.0002,0.0930)`
- 除 4.5 m after 为 1×15 s 快速探针（锁竞争，未及 2×20 s 全量）外，其余均为 2×20 s

| 距离/场景 | before acc% (DPS) | after acc% (DPS) | after hits/shots | off | 结论 |
|---|---|---|---|---|---|
| 3 m 静止 | 100.00/100.00 (88.41/88.42、89.41/88.99) | **100.00/100.00 (88.91/88.40)** | 179/179、178/178 | 0 | 保持 100% |
| 3 m 平移 | 92.77/91.46 (76.50/74.50)、92.90/93.29 (77.97/76.05) | **94.38/94.30 (75.00/74.00)** | 151/160、149/158 | 0 | 不劣化（落在冻结基线区间上沿） |
| 3 m 旋转 | 42.31/48.05 (16.41/18.38)、43.37/45.24 (17.88/18.87) | **46.38/52.50 (15.89/20.86)** | 32/69、42/80 | 0 | 不劣化（旋转归 lead，本副本未改跟踪/火控） |
| 4.5 m 静止 | 0.00/0.56 (0.00/0.50) | **100.00 (87.88)**（1×15 s 探针） | 133/133 | 0 | 0→100% |
| 6 m 静止 | 0（检测失效，0 发射） | **73.83/62.62 (39.24/33.28)** | 79/107、67/107 | 0 | 检测修复后可用，仍有 PnP 抖动 |
| 6.5 m 静止 | 未测（锁竞争/时间不足） | 未测 | — | — | 局限；离线分析灯条 <1 px、需 ROI 放大/亚像素，见 §7 |

## 5. 6 m 残余误差定位（PnP/火控）

- **检测已不是瓶颈**：det 均值 1.32（部分帧有多余候选），TRACKING 90%，control 90%。
- **PnP 角点量化是主因**：1 px 宽灯条、板宽仅 ~30 px，角点量化 ±0.5 px ⇒ 深度相对误差 ~1.7%（≈10 cm）。与 GT 离线统计一致：corrected 位置抖动 p50 3.8 cm / p90 9.1 cm（4.5 m 时为 0 cm，因为角点 41 px 且稳定）。
- **火控门控是结果不是原因**：can_fire 仅 32%，拒绝几乎全部是 `unsettled: measured_pitch_lag/measured_yaw_lag`——瞄准指令随 PnP 抖动，云台追不上；能通过门控的时刻弹着是好的（Armor/launch ≈ 71%/64%）。
- 弹着：Body 27/37 发（板下车体），Environment 3/2 发；即瞄准在板上下沿附近抖动，属“精度不足”而非“方向性错误”。

## 6. 复现命令

```bash
# 构建
source /opt/ros/humble/setup.bash
source /home/minsu/RM/work-far/simulation/install_interfaces/setup.bash
cmake -S /home/minsu/RM/work-far -B /home/minsu/RM/work-far/build-exp -DCMAKE_BUILD_TYPE=Release \
      -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build /home/minsu/RM/work-far/build-exp -j4

# 4.5 m 静态 before（原始 config）
bash experiments/run.sh --out /tmp/runs/far_base_45m --scenes static --seconds 20 --attempts 2 \
  --binary build-exp/training --lock --sim-set training.targets_x=-6.5

# 4.5 m 静态 after（c2g 探针；config 使用交付的 configs/simulation.yaml）
bash experiments/run.sh --out /tmp/runs/far_t_B45 --scenes static --seconds 15 --attempts 1 \
  --binary build-exp/training --lock --sim-yaml configs/simulation.yaml --sim-set training.targets_x=-6.5

# 6 m 静态 after（c2g + 远距离检测回退）
bash experiments/run.sh --out /tmp/runs/far_fix_60 --scenes static --seconds 20 --attempts 2 \
  --binary build-exp/training --lock --sim-yaml configs/simulation.yaml --sim-set training.targets_x=-5.0

# 3 m 三场景 after
bash experiments/run.sh --out /tmp/runs/far_fix_30 --scenes static,translation,rotation --seconds 20 --attempts 2 \
  --binary build-exp/training --lock --sim-yaml configs/simulation.yaml

# 分析（GT 仅离线）
python3 experiments/analyze_run.py /tmp/runs/far_fix_60
# 报告数字表
python3 experiments/notes/far_tables.py after6m=/tmp/runs/far_fix_60 ...
```

说明：`--sim-yaml` 是 infra 版 bench 的参数；交付的 `configs/simulation.yaml` 即 after 配置。

## 7. 局限与后续

1. **GT 绝对偏置仅作趋势参考**：GT `armor_*_CENTER` 与真实碰撞板面中心有 **6–8 cm 系统差**（3 m 命中点比 CENTER 低约 7–8 cm；命中区半径 ~6–7 cm），且仿真把灯条 AABB 端点当物点模型，存在固定几何偏置；命中与否以计分面板为准。
2. **6.5 m 未实测**：锁竞争+时间限制；离线看 6 m 灯条已 1 px，6.5 m 更细。预期：检测靠回退仍可出 proposal，但 PnP 角点量化会更差，需要 ROI 放大/亚像素角点（或时间滤波）才能稳定命中。
3. **6 m 精度**：目前 63–74%，瓶颈已不是检测而是 1 px 灯条的 PnP 角点量化（深度 σ≈10 cm）+ 火控 settled 门控被抖动反复关闭。建议下一步：远距离 ROI 2×/3× 上采样后再提角点、灯条端点亚像素拟合、或对 PnP 位置做短时鲁棒滤波（属 tracking 范围，需 lead 决策）。
4. **场景相关性**：本报告只覆盖教室训练场景（含课桌遮挡）；考核现场环境/距离未知。c2g 修正是纯几何标定、与场景无关；检测回退阈值（40/70）与细条门限是本渲染器/相机下的经验值，换场景/曝光需重标。
5. **统计强度**：6 m 只有 2 attempts×20 s 单 session；4.5 m after 只有 1×15 s 探针；3 m after 为单 session。跨 session 重复性未测（infra 冻结基线在 3 m 有 2 session 重复性）。
6. **旋转 3 m**：before 42–48%，after 46–53%（本副本只带 c2g + 检测回退，未改跟踪/火控；旋转优化由 lead 负责，最终以主线数字为准）。
7. **检测 patch 合并方式**：主线最终采用“连续 6 帧严格检测为空才触发回退”的门控版本；本交付 patch 为更简单版本（严格路径无结果即回退），作为证据保留，最终行为以主线代码为准。

## 8. 交付文件

| 文件 | 说明 |
|---|---|
| `experiments/staging/far/configs/simulation.yaml` | c2g 外参修正 + 来源注释（完整文件） |
| `experiments/staging/far/lessons/lesson03_detection.cpp` | 基于主线当前版本的远距离检测回退完整文件（供对照） |
| `experiments/staging/far/lessons/lesson03_detection.cpp.far.patch` | 同上，unified diff（证据保留，主线已手工合并门控版本） |
| `experiments/staging/far/far_report.md` | 本报告 |
| `experiments/staging/far/evidence/` | 关键 run 的 analyze_run 摘要（before/after/probe） |
| `experiments/staging/far/SHA256SUMS` | 以上文件 SHA256 |
