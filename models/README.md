# 自瞄双模型冻结包（Round 24 · 2026-11-30）

本目录是《总结与考核》自瞄项目的两个检测模型在本轮（Round 24）的**冻结交付**：

| 模型 | 形态 | 是否含权重 | 说明 |
|---|---|---|---|
| **模型1 · OpenCV 传统视觉线** | C++ 代码（`lessons/lesson03_detection.cpp` 等） | 不需要（无神经网络） | 灯条几何 + 网格精修 + IPPE PnP + 旋转专属全局最优配对；正式计分推荐线 |
| **模型2 · Hybrid 神经网络线** | OpenCV 几何 + YOLO26n-pose 关键点网络 | 需要，见下 | 网络负责装甲板 4 关键点/编号，可作为几何丢检帧的兜底检测源 |

## 1. 权重下载与校验（模型2）

| 文件 | 用途 | 大小 | SHA-256 |
|---|---|---:|---|
| `armor_pose_final_v3_best.pt` | **主交付**（仿真考核域），PyTorch / CUDA worker | 22.5 MB | `3c2f98e47a4b8893b6adb13236a7ac5900e5e4e0fa7a0fd63e5712f2fb2f5c33` |
| `armor_pose_final_v3_640.onnx` | 主交付 ONNX（640 契约，CPU OpenCV DNN 可读） | 9.9 MB | `272a81d2ad7048c939f19fc362696a3bfbff3819f49ca81f0d5b6d2f2bfce7ca` |
| `armor_pose_mixed_v1_best.pt` | 真实域安全回退（real val Pose mAP50 0.780） | 22.6 MB | `7c8133d667454305f9dac535102f18ddf37467b44fecdce411d057117c4924f5` |
| `armor_pose_mixed_v1_640.onnx` | 回退 ONNX | 9.9 MB | `de985a3e645282faa38e249b7816ba8801d4a53c76e770502b5d14be57e49a45` |

校验：`cd models && sha256sum -c SHA256SUMS`。

## 2. 网络契约（不要改，C++ 端按此解码）

- 输入：`1 x 3 x 640 x 640`，letterbox、pad 114、RGB、/255；
- 输出：3 个尺度 `80/40/20`，每个 `1 x 26 x S x S`：`4 box 距离 + 14 类概率 + 8 关键点原始坐标`；
- 关键点解码：`(raw + grid + 0.5) * stride`；顺序标签为 **TL, BL, BR, TR**，C++ 转培训接口 TL/TR/BR/BL；
- 14 类 = 7 标签（B1–B5/BO/BS 与 R1–R5/RO/RS）；`reg_max=1`、one2many 头。

元数据见 `*_640.json`；ONNX 导出/校验脚本与训练细节见 `docs/nn_lab_report.md`。

## 3. 两个模型的指标（同协议：修复后仿真器，2 attempts × 20 s，best-of-2）

| 项（权重） | 基线 opencv | **Round24 opencv** | 基线 hybrid | **Round24 hybrid** |
|---|---:|---:|---:|---:|
| 近静止 3 m（20） | 90.90 | 90.39 | 90.47 | 90.89 |
| 远静止 6 m（20） | 89.90 | 89.97 | 89.91 | 90.40 |
| 平移 4.5 m（25） | 84.93 | 81.95※ | 82.02 | 86.42 |
| 旋转 4.5 m（35） | 70.04 | **78.48** | 66.56 | 72.06 |
| **加权** | **81.90** | **84.03** | **79.88** | **83.08** |

※ 平移单发方差大：同一份 opencv 代码的另一轮完整矩阵为 90.89 / 90.98 / **86.42** / **79.47**（加权 **85.79**）。
旋转项两轮一致 78.5–79.5（基线 70.04，**+8.4~+9.4**）是确定提升；hybrid 四项全部不低于基线。

模型2 网络本体（训练场景 held-out 20%，严格 IoU≥0.5，conf 0.25，全帧 640）：
rotation recall **99.1%**、corner mean/**p50** = 1.91/**1.67** px；translation 100%；
static_near 100%；static_far **100%**（corner 0.97 px）；opencv 丢检子集 recall **97.0%**（rotation，n=202）。

## 4. 复现（在仓库根目录）

依赖：ROS 2 Humble、CMake/OpenCV/Eigen/yaml-cpp、Daedalus 仿真器；hybrid 线另需 CUDA + torch/ultralytics（`RM_POSE_PYTHON`）与 `scripts/pose_gpu_server.py`。

```bash
# 0) 克隆并编译
git clone https://github.com/minsuhnu/hnurmvision_edu.git
cd hnurmvision_edu
git checkout round24-dual-model        # 本轮冻结分支（见 Releases 页也有权重下载）
cd models && sha256sum -c SHA256SUMS && cd ..
bash scripts/build_training.sh          # 生成 build/training

# 1) 模型1（OpenCV 线，正式计分推荐，无权重依赖）
MODES="opencv" PHASES="near far translation rotation" ATTEMPTS=2 ATTEMPT_RETRIES=1 \
  RM_TRAINING_BINARY=$PWD/build/training \
  bash scripts/run_final_acceptance_20261127.sh /tmp/round24-opencv

# 2) 模型2（Hybrid 线：opencv 几何 + 神经网络兜底）
MODES="hybrid" PHASES="near far translation rotation" ATTEMPTS=2 ATTEMPT_RETRIES=1 \
  RM_TRAINING_BINARY=$PWD/build/training \
  RM_POSE_WEIGHTS=$PWD/models/armor_pose_final_v3_best.pt \
  RM_POSE_PYTHON=/path/to/miniforge3/envs/rm-vision/bin/python \
  bash scripts/run_final_acceptance_20261127.sh /tmp/round24-hybrid
```

单项配对 A/B（任何改动都按"同二进制、同会话交替"验证）：

```bash
python3 experiments/ab_eval.py --out /tmp/ab --mode opencv --phase rotation --rounds 2 \
  --arm base=binary:/path/to/frozen_baseline_training \
  --arm cand=binary:$PWD/build/training
```

## 5. 开关（全部默认 = 本轮冻结值，均可回退）

| 环境变量 | 默认 | 作用 |
|---|---|---|
| `RM_ROT_ANCHOR_MODE` | obs | 旋转提前量锚定（`legacy` 回退旧的双计 image_age 行为） |
| `RM_ROT_LEAD_MS` | 25 | 旋转专属额外提前量（ms） |
| `RM_MULTISLOT_ASSOC` | 1 | 四槽位多锚点关联（`0` 回退） |
| `RM_ROTATION_ROBUST_OUTLIER` | 1 | 旋转估计鲁棒越界剔除（`0` 回退） |
| `RM_PAIR_GLOBAL` | 1 | 全局最优配对（运行时有旋转 hint 门控；`0` 回退） |
| `RM_PREVIEW_REUSE` | 1 | 预览复用控制线程检测（`0` 回退） |
| `RM_NN_FALLBACK` | 1 | hybrid 线 NN 全帧兜底（仅旋转模型连续有效时触发） |
| `RM_NN_FALLBACK_MODE` | full | `roi` 改为槽位 ROI 模式 |
| `RM_POSE_CONF` | 0.25 | 网络置信度门限（0.10 更激进、precision 降低） |
| `RM_LOCAL_THRESHOLD_FAST` | 0 | 低延迟局部阈值检测（离线有收益、闭环待验） |

## 6. 备注

- 模型1 没有权重文件：它是纯 C++ 算法（灯条几何 + PnP + 跟踪/预测/火控），冻结代码即冻结模型。
- 模型2 的神经网络在仿真域从"完全不可用"（recall 2.51%）重训到可用（99%+），并以"几何丢检帧兜底"方式接入控制链路；opencv 线不依赖 CUDA/权重。
- final_v3 的真实域 val 略低于原权重（0.725 vs 0.756），这是"仿真考核域优先"的取舍；真实域请用 `armor_pose_mixed_v1_*`。
- 若现场仿真器不含 2026-11-27 的命中判定修复，旋转面板 DPS 会整体下移（对所有考生一致）。

详细报告：[Round 24 升级报告](../docs/round24_upgrade_report.md) · [NN 实验](../docs/nn_lab_report.md) · [旋转实验](../docs/rot_lab_report.md) · [检测实验](../docs/det_lab_report.md)
