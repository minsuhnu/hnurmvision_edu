# 双线自瞄新一轮优化（2026-11-25）

上一轮报告见 [part2a_optimization_report.md](part2a_optimization_report.md)；双线验收条目见
[course_acceptance_checklist.md](course_acceptance_checklist.md)；本轮实验台账见
[../experiments/notes/round7_20261125.md](../experiments/notes/round7_20261125.md)。

## 0. 一句话结论

同一仿真器构建、同一配置、同一计分协议下，对冻结基线 818f0cc7 的 A/B：

| 考核项 | 冻结基线（同环境实测） | 本轮（d5163123） | 变化 |
|---|---|---|---|
| 近静止 3 m（opencv） | 90.4–90.9（旧仿真器构建） | 89.40 / 89.48（100% 命中） | 已在射频上限，无变化 |
| 远静止 6 m（opencv） | 82.94 / 89.41 | **89.90 / 89.89**（100% 命中） | 最差一次 +8%，两次都吃满上限 |
| 中距平移 4.5 m（opencv） | 35.79 / 38.25 | **66.55 / 50.17** | **+66% / +31%** |
| 中距旋转 4.5 m（opencv） | 19.87 / 22.35 / 15.81 / 16.89 | **23.84 / 22.85** | 最好 +7%，最差 +43% |
| 中距平移 4.5 m（hybrid） | 37.25 / 35.76 | **61.09 / 46.73** | **+64% / +31%** |
| 中距旋转 4.5 m（hybrid） | 21.86 / 17.88 | **23.84 / 20.86** | +9% / +17% |
| 远静止 6 m（hybrid） | 85.00 / 71.52 | 57.11 / 73.01 | **不确定**：该场景跨 session 方差本体就有 67–85，2 attempts 不足以下结论 |

两条线在平移项都提升（opencv +66%/+31%，hybrid +64%/+31%），旋转项小幅提升；远静止 opencv 线已经吃满射频上限。

### 0.1 现场建议：按项选线

四个项目里 opencv 线的成绩在每一项都不低于 hybrid 线（近 89.4/89.5、远 89.90/89.89、平移 50–67、旋转 22.9–23.8），
而且不依赖 CUDA/权重/同级工程目录。因此**正式计分建议用 opencv 线**（`--mode opencv`），
把 hybrid 线放到答辩与自由演示：它的价值是“神经网络判编号 + 实测颜色融合”的证据链，
以及跨光照/曝光变化的编号稳定性，而不是这几项面板 DPS。

## 1. 先把口径问题说清楚

- 计分物理（源码实测）：单发 10 伤害；ROS2 链路开火限速 10 Hz → DPS 上限 100；命中 = 8.5 mm 球
  对装甲三角网格 swept cast，装甲 135×124.9×3 mm（含弹半径的有效命中面 ≈152×142 mm），板法线须
  朝前否则降级 Body 不计分；无散布、无空气阻力；4 板 90° 分布、半径 0.202–0.218 m、上仰 15°；
  云台 slerp 限速 2.5 rad/s、误差 ≤max_step 时单帧吸附。
- 本机当前 daedalus 构建与 11-24 评估用的 8a83c8cb 不是同一份二进制，所以 docs/dual_line_assessment.md
  里的 44.74/21.85 **不能直接和今天的结果比较**。本文所有 A/B 都用同一环境下的冻结基线二进制对照。
- 本地 20 s 面板 DPS 仍不是正式分：正式分要按现场同场考生第 90 百分位归一化。

## 2. 诊断：平移的瓶颈是运动模型，旋转的瓶颈是换板跳变

离线复算（原始 aim.jsonl/gt.jsonl，脚本见 experiments/notes/round7_20261125.md）：

1. 4.5 m 平移靶的真实轨迹是标准正弦 A≈0.483 m、ω=2.000 rad/s；程序跟踪到的板心位置噪声只有
   0.27 cm(p50)/0.67 cm(p90) —— **观测量本身极准**。匀速模型在 0.21 s 提前量下横向误差 9.3 cm(p50)，
   而正弦模型（oracle）只要 0.6 cm。也就是说平移靶的差距几乎全部来自“用匀速外推正弦运动”。
2. 4.5 m 旋转靶的板心观测在换板瞬间跳变 0.12–0.3 m（2 rad/s、4 板 90° → 每 0.35–0.79 s 一次）。
   跨跳变的短窗差分速度完全失真；把这段速度接进预测会出现 0.3–0.6 rad 的指令跳变。
3. 板法线（plate_normal）看似是理想的旋转相位观测量，但实测等效角速度只有 0.5–1.2 rad/s（真值 2.0）：
   网格修正里的安装先验把它压缩了，不能直接当相位用。这是本轮“整车旋转模型”失败的直接原因。
4. 6 m 静止靶的低分来自 **控制中断**：TEMP_LOST 占 10–20%，can_fire 只有 57–75%；两次 attempt
   一次 100%、一次 84–93%。目标本身不动，丢检纯粹是漏检链路问题。

## 3. 本轮实现（可回滚、可复现）

### 3.1 运动模型库（新增 include/motion_predictor.hpp、src/motion_predictor.cpp）

- 模型族：Linear（匀速）/ Quadratic（匀加速）/ Sinusoid（单频正弦）/ Turret（整车旋转，默认关闭）。
  三个坐标（视线方向、横向、竖直）同时建模，视线方向运动不会被丢掉。
- **匹配提前量在线验证**：每帧用 h=200 ms 之前的数据拟合、预测当前观测，比较横向+竖直误差并做 EMA；
  模型选择带 20% 相对滞回，避免逐帧切换造成瞄点抖动（实测切换抖动会让 40% 帧被开火门控拒绝）。
- **三层护栏**（这是把“模型可能更差”的风险关掉的关键）：
  1. 绝对精度闸门：验证误差 ≤60 mm；
  2. 相对改进闸门：至少比匀速外推好 25%；
  3. 一致性护栏：0.2 s 预测偏离当前观测 >1 m、或与匀速预测偏离 >0.8 m → 立即回退匀速。
  任一条件不满足，`Target.motion.valid=false`，瞄准走原来的 `position + velocity*dt`。
- **跨跳变保护**：多项式/正弦模型窗口内出现板间跳变即作废；换板后的首帧不外推。

### 3.2 短时 coasting（src/lesson04_runtime.cpp）

漏检 ≤50 ms 时用运动模型外推继续输出目标估计（`coast_ms`），不再立刻进 TEMP_LOST。
目标不动时这只是“把丢检的 1–3 帧接回来”，对 6 m 静止靶收益最大；对旋转靶相当于少一次重捕。

### 3.3 现场稳健性与安全（文档核对发现的问题）

- 俯仰机械限位：`pitch_limit_rad`（默认 0.785），超过即判无效指令停止控制 —— 补齐第二讲 §3.4 要求。
- 分辨率：`image_width/height` 可配置，且运行时会按实际图像尺寸更新标定宽高（原来硬编码 1440×1080，
  现场换分辨率会让选板锚点与角点边界全部错位）。
- `scripts/run_realtime.sh`：默认后端从 hybrid 改为 **opencv**（与文档一致、不依赖 CUDA/权重）；
  新增 `--fire`，在临时副本里把 `allow_fire` 置 true，仓库默认 YAML 仍保持 false。
- 开火指令短间隙容忍：控制中断 ≤100 ms 时保留上一帧指令用于跳变判据（`control_gap_hold_ms`），
  减少“每次短暂丢检都要重新等一帧”的无谓损失。

## 4. 负结果（保留，不当作成果）

| 实验 | 观测 | 结论 |
|---|---|---|
| 整车旋转（Turret）模型 | 板法线角速度被压缩 0.5–1.2 rad/s（真值 2.0），相位估计不可信；验证误差 0.18 m | 默认关闭，保留开关 |
| 弹道距离平滑（smooth_range） | 旋转靶 4 attempts mean 14.2（不开 19.3）；引入 ~0.2° 俯仰系统偏移吃掉 0.4° 到位容差 | 默认关闭 |
| 模型无闸门直接启用 | 旋转靶所有模型误差 0.17–0.23 m 仍被采用，指令甩出 0.64 rad 丢目标（旋转 7.95–10.43） | 已加入三层护栏 |
| 模型速度接入 velocity_valid | 换板帧抢射，旋转命中率下降 | 回退：模型只用于命中时刻预测 |
| 关联同时预测四槽位 + 换板不清状态 | 控制率 98.7%、重捕 0，但命中率下降（抢射+旧模型污染） | 回退到基线状态机 |

## 5. 复现

    # 本轮构建
    bash scripts/build_training.sh

    # 评估协议：4.5 m 平移 + 旋转（2 attempts）
    bash experiments/run.sh --out <NEW_DIR> --detector opencv --scenes translation,rotation \
      --seconds 20 --attempts 2 --lock --binary build/training \
      --tracking configs/lesson05_tracking.yaml --sim-yaml configs/simulation.yaml \
      --sim-set training.targets_x=-6.5 --sim-set training.translation_amplitude=0.5 \
      --sim-set training.translation_period=3.14159265 --sim-set training.rotation_speed=2.0

    # 唯一有效对照：冻结基线二进制 + 冻结配置
    bash experiments/run.sh --out <BASE_DIR> --detector opencv --scenes translation,rotation \
      --seconds 20 --attempts 2 --lock \
      --binary /home/minsu/RM/frozen/final_20261124_2045/training \
      --tracking /home/minsu/RM/frozen/final_20261124_2045/configs/lesson05_tracking.yaml \
      --sim-yaml /home/minsu/RM/frozen/final_20261124_2045/configs/simulation.yaml \
      --sim-set training.targets_x=-6.5 --sim-set training.translation_period=3.14159265

    # 现场启动（开火）
    bash scripts/run_realtime.sh --mode opencv --fire

## 6. 仍未闭环

- 旋转靶仍在 20–24 DPS 量级（板宽 135 mm、4.5 m 时横向容差约 ±0.86°），换板锯齿决定了这里的天花板；
  要进一步需要“能穿过换板的相位模型”，本轮尝试（板法线）失败，下一步应改用位置域相位 + 换板周期估计。
- hybrid 远静止 6 m 本轮 A/B 不显著（57–73 vs 71–85），需要 ≥6 attempts 才能定论；已知机制是
  `measured_pitch_lag` 把 can_fire 压到 57–77%：俯仰容差 0.4° 对应 6 m 处 4.2 cm，而 PnP 的 z 抖动
  在 6 m 就有这个量级。下一步应做“俯仰指令低通 + 距离长时平滑（仅静止场景）”的条件化方案。
- 旋转项的换板周期（0.35–0.79 s）本身就是可观测量，用它做“换板感知”的相位模型是下一轮最值得做的方向。
- 本地成绩仍不是正式分；现场需按同场第 90 百分位归一化。