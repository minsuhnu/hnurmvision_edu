# 第九章 工程化与证据链：让结论可复现

%% 答辩时最容易被低估、也最能拉开差距的部分：**你不仅要把系统做出来，还要证明它可复现、可回退、可交接。** 本章讲现场启动、稳定性、A/B 协议、证据管理与代码质量。

## 9.1 工程成熟度全景

| 维度 | 现状 | 证据 |
|---|---|---|
| 迭代规模 | 从课程骨架到当前版本共 53 个提交，Round7→Round24→Sprint | git log；README |
| 双线交付 | A 纯 C++；B 含 YOLO26n-pose 权重 + ONNX | models/README、SHA256SUMS |
| 实验体系 | 闭环 bench、离线回放、A/B 配对、26 项消融 | experiments/、docs/ab_protocol.md |
| 证据包 | Round11/12/13/16/24、11-27 验收、12-01 sprint、12-02 live | submission/ |
| 稳定性 | 12-02 8 会话 0 崩溃、16/16 attempt 有效 | 12-02 评估附录 A |
| 已知风险 | 配置错位、权重路径、X11、仿真器版本、长时压测未做 | 风险表 |

## 9.2 现场启动与冻结包

正式计分只走一个入口：

`bash scripts/run_realtime.sh --mode opencv --fire`

它负责设置 ROS2 环境、`ROS_DOMAIN_ID`、动态库路径、仿真资产路径，并把**主跟踪 YAML** 传给程序。注意：直接跑 `build/training` 会退回 `configs/lesson04.yaml`（少 30+ 调优参数），这是现场 P0 风险。

现场冻结包建议包含：

| 文件 | 作用 | 校验 |
|---|---|---|
| `build/training` | 主程序二进制 | SHA-256 与归档一致 |
| `configs/simulation.yaml` | 相机内参/外参/火控 | 哈希 |
| `configs/lesson05_tracking.yaml` | 全部跟踪/预测/瞄准参数 | 哈希 |
| `models/armor_pose_final_v3_best.pt` | 仅 B 线 | SHA `3c2f98e4…` |
| 一页启动命令 | 两个终端、顺序、检查点 | 打印 |
| 30 秒重启流程 | 保留仿真器、先导出面板、重启程序 | 演练 |

::: warning 外参是“一改就归零”的参数
`t_camera2gimbal = [-0.0393, 0.0002, 0.0930]` m，原点是枪口。历史上把它改回 0，4.5 m 静止靶从 133/133 变成 0 命中。现场只改演练过的参数；启动后先看第一项是否正常。
:::

## 9.3 稳定性：已经修过的坑

| 问题 | 现象 | 修复 |
|---|---|---|
| PnP 候选全空空指针 | bloom=0.5 时 100% SIGSEGV | 2026-11-27 P0 修复；bloom 回归通过 |
| 仿真器关闭 SIGABRT | 关闭时 tcache/pthread 断言 | 已知、发生在分数导出后；流程改为“先导出再关窗” |
| 平移场景训练进程崩溃 | 历史崩溃 | 随 P0 修复关闭；12-01 两轮 8 attempt 全有效 |
| hybrid worker 残留/启动超时 | 异常退出可能残留进程 | 脚本清理；现场 `pgrep` 检查 |
| 旋转关联失败重捕 | 控制中断 66 段/4.3 s | Q 层补丁：保持 + coast，中断降到 19 段/1.06 s |
| 结果过期 | 追着过去的世界打 | result_age≤150 ms 才发布；50 ms keepalive |

## 9.4 实时性工程：让慢不阻塞准

- **单槽覆盖**：主线程/处理线程/IO 各自只保留最新一帧/任务，旧任务被覆盖并计数。自瞄要的是最新世界，排队只会让延迟累积。
- **completion-wake + republish**：处理完成立即唤醒主线程发布；每个输入帧重发最近结果；50 ms 无新结果 keepalive（hold、shoot=false）。历史 result_age p99 降 18–95 ms。
- **旁路隔离**：预览、日志、图像落盘都走独立线程/降频，不阻塞控制；现场可关预览/日志换 0.5–1 DPS。
- **火控门控**：云台到位才开火，避免“指令跳变/未到位”的无效射击。

## 9.5 A/B 协议：答辩可信度的核心

| 要素 | 做法 |
|---|---|
| 同二进制 | 基线/候选必须是同一次构建的产物，禁止跨版本比较 |
| 同会话交替 | A,B,B,A 交替，抵消热机/环境漂移 |
| 同协议 | 2 attempts × 20 s，best-of-2；同仿真器/配置/靶参数 |
| 配对差 | 比较每轮配对差，而不是两组均值 |
| 护栏 | mean −1.5 / best −1.0 DPS 的 guard band；输出 PASS/REGRESS |
| 证据 | 保存 SHA、协议参数、run_summary、aim.jsonl |
| 负结果 | 保留开关与回退路径，写进报告 |

::: data 为什么单次 A/B 不够？
远静止单发 σ≈16.9 DPS，n=4 时标准误仍约 8.5；1.5 DPS 的门限比噪声还小，零差异也有约 20–25% 概率误判 REGRESS。所以要用 3 round + 配对差，不能拿一次“看起来更好”就宣布胜利。
:::

## 9.6 证据链与数据管理

当前证据分三层：

| 层 | 位置 | 状态 |
|---|---|---|
| P 层（冻结评估） | `submission/sprint_20261201`、`/tmp/dsh_eval/verify_*` | 12-02 live 证据在 /tmp，**未入库** |
| Q 层（当前补丁） | `/tmp/dsh_eval/ab_rotkeep2`、`/tmp/dsh_eval/final_opt` | 未提交、未入库 |
| 历史层 | `submission/round11…round24`、`docs/*.md` | 已归档 |

::: warning 考前必须做的一件事
把 `/tmp/dsh_eval` 的 live 证据复制进 `submission/`（只读复制，不改代码），否则重启/清理 /tmp 后答辩无法引用“12-02 实测”。这是零风险、高收益的动作。
:::

## 9.7 代码质量与已知问题

| 类别 | 问题 | 影响 |
|---|---|---|
| 无锁全局 | 检测层两个 hint（rotation split / global pairing）被预览线程与处理线程同时读写 | 理论 UB；当前未观察到事故 |
| 死配置 | `fire_min_facing=0.5` 恒真；`prediction_horizon_ms` 仅预览；部分 mesh 权重硬编码 | 答辩被问“这个参数有用吗”要能说清 |
| 半死参数 | 滤波器速度输出被短窗最小二乘覆盖，`accel_psd` 调“速度”无效 | 调参陷阱 |
| 默认陷阱 | 直接跑二进制用 lesson04.yaml；hybrid 默认权重回退；CPU ONNX 文件名不存在；display 需 X11 | 现场 P0 |
| 未验证 | 长时压测、ASAN、真实域外观鲁棒性、换向实验 | 主动承认，别硬说 |

## 9.8 复现命令（答辩可现场演示）

```bash
# 构建
./scripts/build_training.sh

# 启动（两个终端）
./scripts/run_simulator.sh
bash scripts/run_realtime.sh --mode opencv --fire

# 单模式 A/B（示例）
python3 experiments/ab_eval.py --out /tmp/ab --mode opencv --phase rotation --rounds 2 \
  --arm base=binary:/path/to/frozen_baseline_training \
  --arm cand=binary:$PWD/build/training

# 官方四项（示例）
MODES="opencv" PHASES="near far translation rotation" ATTEMPTS=2 ATTEMPT_RETRIES=1 \
  RM_TRAINING_BINARY=$PWD/build/training \
  bash scripts/run_final_acceptance_20261127.sh /tmp/acceptance
```

## 9.9 现场检查清单（贴在手边）

1. 启动仿真器 → 看到训练场地；
2. 启动程序 → 确认打印的 Detector/Tracking YAML/仿真器版本与预期一致；
3. 面板 shots 增长、work_mode=AUTO_AIM、bullet_speed>0、反馈新鲜；
4. 热身 5–10 s 不计分；确认槽位是当前项（防“假旋转”）；
5. 每项用满 2 次；两次之间不改参数；
6. 崩溃：保留仿真器 → 先导出面板 → 30 s 内重启 → 用第二次机会；
7. 结束：先导出/截图面板，再关仿真器（关闭 SIGABRT 是已知现象）；
8. 全程不碰键盘/鼠标/云台/参数。

::: defense 工程能力怎么讲
“我的工程能力体现在三件事：第一，所有改动都有同二进制 A/B 和回退开关，负结果也保留；第二，现场只走冻结包 + 一个启动脚本，避免配置错位；第三，我把已知的坑写成了清单，包括外参、权重路径、X11、仿真器版本、30 秒重启。工程不是‘代码能跑’，而是‘在陌生环境里也能稳定跑’。”
:::
