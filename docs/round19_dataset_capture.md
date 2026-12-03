# 用仿真器生成"带真值的数据集"（方向 1 的落地通道）

《总结与考核》方向 1 要求"检查标注、补样本、加难例、用错误样本反推数据缺口"。本项目不需要
手工标注：仿真器自带两条数据通道，本轮已验证可用。

## 通道 A：`--audit-capture-out`（真实训练场景、带真值、后噪声 RGB）

```bash
cd <某个空目录>            # 数据集输出目录（可写）
export BEVY_ASSET_ROOT=/home/minsu/RM/hnurmvision_edu/simulation/simulator   # 关键：否则找不到 .glb
source /opt/ros/humble/setup.bash && source .../simulation/install_interfaces/setup.bash
export LD_LIBRARY_PATH=.../simulation/simulator/bin/lib:$LD_LIBRARY_PATH
DAEDALUS_AUDIT_MAX_FRAMES=60 \
  .../simulation/simulator/target/release/daedalus --audit-capture-out /home/minsu/RM/audit_ds
```

产物（本轮实测 16 帧）：

```
audit_ds/part2c2_dataset_<id>/images/*.png      # 后噪声 RGB8、原始分辨率、无缩放
audit_ds/part2c2_dataset_<id>/metadata/*.json   # 每帧一份：相机内参/外参 + 每个装甲的 4 角点真值
audit_ds/part2c2_dataset_<id>/events/           # 写入失败等事件
```

metadata 里可直接用于"识别/位姿评测"的字段：

| 字段 | 内容 |
|---|---|
| `camera.K_actual_from_projection` | 实际内参（1303.6752 / 720 / 540，与课设一致） |
| `camera.T_B_from_C` | 相机光心在 Bevy 世界系的位姿（同一次 extraction，非事后查询） |
| `targets[].T_B_from_O` / `T_B_from_S` | 装甲板在世界的位姿（O=归一化装甲系、S=车体系） |
| `targets[].POSITION_O_planar_m` | 装甲四角点在装甲系（米）——投影即得像素真值 |
| `targets[].armor_label` / `armor_type` / `training_target` | 类别（Three/Four/InfantryTwo…）与所属训练靶（kind 0/1/2） |
| `scene.selected_training_target_kind` | 当前场景是静止/平移/旋转 |
| `noise` / `image` / `binding` | 噪声施加方式、图像元数据、GPU 拷回绑定（可审计） |

## 通道 B：`--auto-gen`（大规模姿态扫描，通用装甲数据集）

`daedalus --auto-gen` 会按 2–8 m × 每 30° yaw × 每 15° pitch（13×13×7 = 1183 个位姿）
自动摆放 HERO 并落盘 `dataset/{images,label}`，无需训练程序、无需 ROS 话题。适合做
"通用装甲检测/位姿"的大规模训练/验证集；与通道 A 的区别是：**通道 A 是我们的真实场景
（我们的相机、我们的 vehicle.glb、我们的光照），通道 B 是通用 HERO 视角扫描**。

## 与现有工具链的衔接

- 检测器离线回放：`experiments/replay_detection.cpp`（读图像列表，输出每帧检测角点 JSON），
  可直接在通道 A/B 的图上跑，与 `POSITION_O_planar_m` 投影真值比对，得到**召回率/精度/角点误差**。
- 逐发归因：`experiments/round13/gt_armor.py`（vehicle.glb 真值几何）+ `analyze_shots.py`。
- 位姿网络：hybrid 线用的权重是课程给的 `week3_submission/03_improved_pose/weights/best.pt`；
  有了通道 A/B 的数据就可以做"角点误差/类别稳定性"评测，再决定是否微调。

## 本轮结论

- 通道 A 已验证可产出**带真值的真实场景数据集**（16 帧/次，`DAEDALUS_AUDIT_MAX_FRAMES` 可调大）。
- 通道 B 的 `--auto-gen` 是内置的大规模数据集生成模式（代码在 `simulation/simulator/src/auto_gen.rs`），
  本轮未跑满（1183 个位姿耗时较长），留给下一轮做模型评测/微调。
- **这补上了方向 1 最关键的"数据从哪来"问题**：不用手工标注，用仿真器真值即可。
