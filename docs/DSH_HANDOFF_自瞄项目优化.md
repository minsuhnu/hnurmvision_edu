# 自瞄项目交接说明（交给 DSH）

更新时间：2026-11-24  
仓库：`/home/minsu/RM/hnurmvision_edu`  
用途：让 DSH 在理解现有工程和验收约束后，继续做可复现、可比较的自瞄优化。

## 1. 给 DSH 的首要指令

请先通读本说明列出的核心源码、验收报告和最近实验记录，再提出优化方案。当前工作区含大量未提交修改和未跟踪文件，是有效的进行中成果。开始前检查 `git status` 与 `git diff`，不得执行 `git reset`、`git checkout`、`git clean`、强制覆盖、批量格式化或重写历史；不要删除、改写或覆盖 `submission/` 内的既有证据。先在独立分支或可恢复副本里工作，并把每项修改、实验条件、指标和失败结果记下来。

优化目标不是“改完看起来更好”，而是在相同仿真器、相同配置、相同计分协议下，提升移动/旋转目标的命中表现，同时控制闭环延迟、误发和 off-target。先复现基线，再每次改一个因素；测试结果若不改善或不稳定，应保留结果并回退该项优化。

## 2. 项目范围与当前状态

这是跃鹿战队 RM 算法组第二阶段培训工程，现有代码已从最初 IO 骨架扩展为 ROS2 输入输出、装甲板检测、PnP 与连续跟踪、预测瞄准、开火门控以及 Daedalus/Bevy 仿真验收。C++ 主程序与 Rust 仿真器是两个独立进程，通过 ROS2/DDS 通信。

截至 2026-11-24：

- 第四、第五讲课程验收材料已经存在。第五讲 2026-11-21 报告记载：静止靶 273/273（100%），平移靶 227/244（93.03%）；该成绩只代表报告中指定的约 3 m 教学场景，不能外推到旋转、遮挡、远距离或实机。
- 2026-11-24 新增/整理了旋转目标、双检测后端对照、字符识别离线试验等记录。旋转基线约 39–44% 命中率；双后端试验显示 Hybrid 在平移场景两次均为 0 命中，而 OpenCV 平移基线两次约 94–98%。Hybrid 结果是清晰的优化优先项，但原因尚未被唯一定位，不能只凭这一组结果直接归因于分类器、跟踪器或时延。
- OpenCV 实时基线在 59.3–59.9 processed FPS；典型处理耗时 p50 约 13.8–14.2 ms，p95 约 16.1–18.8 ms；观测到处理结束的年龄 p50 约 44–46 ms、p95 约 52–55 ms。
- Hybrid 实时试验约 38.8–41.2 processed FPS；处理耗时 p50 约 20–24 ms、p95 约 35–42 ms；结果年龄 p50 约 59–63 ms、p95 约 78–83 ms。静止仍 100%，平移两次没有发射命中。请先查日志确定控制停发在哪个门控/状态，不要将零命中误写成“识别一定失败”。
- 旋转控制组两次分别为 52/119（43.70%）和 44/112（39.29%），约 14.6–17.3 教学 DPS。第二次录屏返回非零，成绩仍记录在 JSON；需区分算法计分与录屏故障。
- 工作区未提交状态可见于 `submission/live_dual_20261124/manifest.json`、`submission/part2a_sim_20261124/manifest.json`。HEAD 记录为 `1aa9b7e2b200d4483622e5d67b53300a2b393d30`，但其后的本地修改才是上面多数实验实际使用的代码。必须通过 manifest 哈希/实验配置识别真实代码版本，不能只 checkout 该 HEAD 就声称得到当前基线。

## 3. 目录与核心文件

| 路径 | 职责与阅读重点 |
|---|---|
| `lessons/lesson02_io.cpp`, `io/io_context.hpp`, `io/config.*` | ROS2 图像、反馈、云台指令收发；图像时间戳、IMU 姿态历史插值、命令安全校验/发射门控。先理解时间与坐标单位。 |
| `lessons/lesson03_detection.cpp` | OpenCV 灯条检测与配对、Pose26 推理解码、Hybrid 合并策略。当前在线默认 `RM_DETECTOR=opencv`；可选 `hybrid` / `pose`。 |
| `include/types.hpp` | 模块间契约：`Armor` 四角顺序 TL,TR,BR,BL；`Target` 是 IMU 稳定系位置/速度；`Command` 的绝对 yaw/pitch 单位 rad，距离 m。 |
| `lessons/lesson04_tracking.cpp`, `src/lesson04_runtime.cpp`, `include/tracking_state.hpp` | IPPE 双候选、装甲板中心参考转换、选板/关联、状态机、速度估计、预测；网格观测修正依赖指定直立仿真模型。 |
| `lessons/lesson05_aiming.cpp`, `include/ballistics.hpp`, `include/fire_control.hpp`, `include/pose_history.hpp` | 低伸弹道解、图像处理年龄与飞行时间的移动目标截击迭代、姿态插值、云台稳定判断。无效/未收敛输入应拒绝控制。 |
| `src/realtime_processor.cpp`, `include/realtime_processor.hpp`, `src/main.cpp` | 单个工作线程处理最新帧，可能覆盖待处理帧；串接检测→跟踪→瞄准；预览、命令发布、时延/轨迹日志。检查丢帧、结果过期和显示与控制使用帧的一致性。 |
| `scripts/pose_gpu_server.py`, `include/pose_inference.hpp`, `src/pose_inference.cpp` | 可选 CUDA Pose26 worker，经本机 Unix socket 提供推理；不是 ROS 服务。Worker 对模型输出形状有断言，失败不可静默降级 CPU。 |
| `configs/simulation.yaml`, `configs/lesson04.yaml`, `configs/lesson05_tracking.yaml` | IO/相机与运行参数；第五讲配置使用独立 80 ms 速度窗口。训练靶的模型点/资产校准对当前仿真几何有假设。 |
| `simulation/simulator/` | Rust/Bevy Daedalus 仿真器、资产、物理碰撞计分、ROS2 topic、场景和渲染设置。复现实验必须保证仿真器和主程序使用同一套协议及预期版本。 |
| `simulation/ros2/hnurm_interfaces/` | 本项目 ROS2 消息定义；改接口时同步检查 C++ 和 Rust 消费者。 |
| `test/`, `CMakeLists.txt` | 第四讲 PnP/跟踪、第五讲瞄准的独立测试开关：`BUILD_LESSON04_PNP_TEST`、`BUILD_LESSON05_TEST`。测试是数值/逻辑测试，不替代闭环命中验收。 |
| `docs/lesson04_*.md` | 算法约定、工程基线、验收记录和方案对比。以带日期报告及对应 evidence 为准，旧 README 的“骨架尚未实现”描述已过时。 |
| `submission/week05/final_20261121/` | 第五讲课程验收基线，含完整配置、日志、计分 JSON、视频与验收报告。 |
| `submission/live_dual_20261124/` | OpenCV/Hybrid 各场景实跑摘要、manifest、输入快照与分析脚本。优先读 `summary.json` 和 `manifest.json`。 |
| `submission/part2a_sim_20261124/` | 旋转目标基线和录屏/构建/配置记录；重点 `rotation_results.json`。 |
| `submission/neural_replay_round5/`, `submission/part2a_vision_20261124/` | Pose/字符识别的被动离线回放和对比。离线分类或已有图像上的正确率不等于在线自瞄性能。 |

不要将 `build*`、`simulation/*/target`、`simulation/build_interfaces`、`simulation/install_interfaces` 等生成文件当作源代码阅读或修改目标。`submission/` 的证据文件中有旧轮次、失败轮次和调试数据；先读 manifest/report，确认轮次和指标口径。

## 4. 在线数据流与主要算法

```text
Daedalus 相机图像 + 反馈（云台姿态/弹速等）
  → ROS2 IoContext 读取并配对图像时间、IMU 历史
  → RealtimeProcessor 最新帧工作线程
  → 检测（OpenCV / Pose / Hybrid）
  → IPPE 位姿与目标关联/短时跟踪/速度估计
  → 按当前图像延迟 + 弹道飞行时间预测拦截位置
  → 输出 yaw/pitch/distance 和 shoot request
  → IO 安全检查、云台反馈稳定判定、allow_fire 门控
  → 仿真器接收指令并用物理碰撞/计分面板评价
```

检测坐标角点为左上、右上、右下、左下。PnP 在相机光学坐标中求解后转换到 IMU 稳定坐标；弹道模型使用 x 向前、y 向左、z 向上。所有新增计算必须明确时间基准、坐标系、角度单位及是否含处理延迟/弹丸飞行时间。

当前实时处理的队列是“单个可覆盖 pending job”：这是降低端到端时延的设计，意味着有可能跳过帧。不要为了追求处理帧数而无条件改成无界 FIFO；要同时看 FPS、overwritten、控制间断、结果年龄和运动场景得分。

## 5. 现有验收命令和对照口径

依赖为 Ubuntu 22.04、ROS2 Humble、C++17、OpenCV 4.5.4、Eigen3、yaml-cpp、CMake、Rust 1.95.0；当前工作站已有构建产物，但不同 DSH 运行环境需先核对依赖。历史第五讲报告中提供完整命令：

```bash
source /opt/ros/humble/setup.bash
source simulation/install_interfaces/setup.bash
cmake -S . -B build-week05 -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_LESSON04_PNP_TEST=ON -DBUILD_LESSON05_TEST=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build build-week05 -j2
ctest --test-dir build-week05 --output-on-failure
```

新验收目录必须不存在，避免覆盖：

```bash
bash scripts/run_lesson05_acceptance.sh submission/week05/new_run \
  --seconds 30 --record --tracking-config configs/lesson05_tracking.yaml
```

验收入口在 `submission/week05/run_acceptance.py`，默认依赖已有编译的 Daedalus 与显示环境。若环境或仿真界面和脚本假设不符，先检查脚本/README，不要改评分规则来迁就结果。

基准对比至少包含：每场景多次运行；shots、hits、accuracy、DPS、off-target；processed FPS/帧覆盖；processing p50/p95/p99；观测年龄 p50/p95/p99；无控制间断；构建/CTest/运行退出状态。固定靶、平移靶、旋转靶分开统计。先复用同一原始图像做离线消融，再做闭环仿真；两种证据不可互相替代。

## 6. 建议的后续优化顺序

1. **复现并定位 Hybrid 平移零发射。** 对照 OpenCV/Hybrid 的 detection log、aim log、tracking phase、velocity_valid、control/shoot request、IO 反馈和实时窗口。先判断问题在检测输出、板型/类别过滤、连续关联、跟踪速度门控、瞄准无解、云台火控门控，还是时延。小范围、单变量地修复后复跑双后端对照。
2. **提升旋转目标性能。** 现有匀速平移状态模型和短窗线性速度估计对转动/角速度目标可能不足。先从已有真实传感反馈和时序日志估计误差；比较匀速、带角速度/模型选择或 EKF 等方案时，确保同一场景、相同随机条件和统计口径。不要把新模型只在平移数据上的收益称为旋转泛化。
3. **诊断端到端时延与过期预测。** 分开测图像采集年龄、检测、PnP/跟踪、瞄准、IO 发布及弹道时延；保持命令按最新可信结果发出。检查高 p95、结果年龄和帧覆盖如何影响旋转/移动靶，而不是只优化平均推理毫秒数。
4. **校准观测和模型边界。** 目前网格修正基于直立仿真灯条几何/安装先验，真实相机畸变、倾斜、遮挡、大板、曝光变化未充分验收。先加具备明确真值的测试，再考虑鲁棒 PnP/滤波改动。
5. **模型后端验证。** Pose/Hybrid 依赖外部 Pose26 权重和自定义解码。权重可能位于 `/home/minsu/RM/week3/week3_submission/03_improved_pose/weights/best.pt`，DSH 环境不一定有访问权。报告中应列出权重 hash、模型接口、阈值、尺寸/预处理和推理设备；离线数据分类结论不能替代闭环成绩。

每步交付：问题定位证据、最小改动、改动前后对照表、回归测试结果、未解决风险和可复现命令。任何优化如果牺牲 off-target 安全、命令失效保护或输入时间戳一致性，应视为不合格。

## 7. 必须遵守的事实与安全边界

- 目标真值用于验收/误差计算，不得进入在线控制路径；不得通过改计分器、碰撞几何或测试时长制造提升。
- 默认项目配置 `allow_fire: false`。只在隔离仿真验收配置中打开模拟开火；不要连接或控制真实机器人/发射器。
- 对无效时间戳、陈旧输入、PnP 无解、状态失锁、速度不可信、迭代不收敛或异常浮点值，应采取不发射的 fail-closed 行为。
- 不声称单次/两次仿真结果证明普遍性能。区分仿真、被动回放、数值单测、课程验收与实机验证。
- 不要把三讲以来的教学分支逻辑简化成通用 RM 视觉方案；配置、几何先验和坐标约定都可能是场景专用的。

## 8. 可直接发给 DSH 的任务提示

> 请先阅读 `docs/DSH_HANDOFF_自瞄项目优化.md`，再阅读其中列出的核心源码、`docs/lesson04_acceptance_report.md`、`docs/lesson04_algorithm_notes.md`、`submission/week05/final_20261121/acceptance_report.md` 以及 `submission/live_dual_20261124/summary.json` 和对应 manifest。先检查当前工作区状态并保护全部未提交修改，不得清理、重置或覆盖现有提交材料。
>
> 第一阶段只做诊断：复现现有基线，重点解释为什么 2026-11-24 Hybrid 平移目标两轮为零发射/零命中，而 OpenCV 平移基线约 94–98%；另外分析旋转靶约 39–44% 的主要误差来源。请沿检测→跟踪→瞄准→IO 门控逐帧/逐阶段核查，给出有日志或代码依据的原因排序，区分事实与假设，不要先大改代码。
>
> 第二阶段提出最小、可回滚的优化实验，每次只改变一个因素。保持仿真器、计分规则、场景配置、随机条件及测量口径一致，报告多轮命中率、DPS、off-target、时延分位数、processed FPS/丢帧和控制间断；保留失败结果。任何改动前后都运行相关单元测试，并用独立闭环仿真验证。在线控制不得使用 ground truth；默认禁止接真实发射器；不要降低安全门控来提高表面命中率。完成后提交改动文件、实验报告、复现命令和未解决问题。

