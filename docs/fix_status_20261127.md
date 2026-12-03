# 验收整改修复状态（2026-11-27）

- **基线**：分支 `round23-fixes`，HEAD `9fa2f9b`（W2 `2d6602d` + W6 `9fa2f9b` 已合入；
  本分支 `wt/docs` 基于该提交 rebase）。
- **依据**：[2026-11-26 验收报告](final_acceptance_report_20261126.md) §7.3/§9；
  [策略审计](strategy_audit.md) §3.2/附录 B；
  [2026-11-27 冻结复测包](../submission/final_acceptance_20261127/README.md)。
- **状态图例**：`未开始` / `进行中` / `已修复待验证` / `已回退` / `待主控更新`。
  本表由 W8 文档任务建立，P1/P2 策略项状态由主控在 A/B 后更新；**未实测的数字一律留空/TBD，不预填**。
- **变更记录**：① 2026-11-27 初版基于 `93dd382` 建立；② 同日按 W2 `2d6602d`（target_filter/
  history/max_range 接线、hybrid yaml 清理）更新 C1–C4/C8 状态与代码行号（修复 guard 从 :770
  移到 :839-845）；③ P0 修复本身未变。

## 1. 验收报告 §9 整改项状态

| 编号 | 问题 | 验收影响 | 当前状态 | 落点 / 证据 | 下一步（负责人） |
|---|---|---|---|---|---|
| **P0-1** | 训练进程空指针崩溃（修复前 `src/lesson04_runtime.cpp:770`） | 直接消耗 25 分平移项两次机会；bloom=0.5 / 7.5 m 100% 复现；混场长会话高发 | **已修复待验证** | commit `93dd382`：guard 现位于 `src/lesson04_runtime.cpp:839-845`（W2 后行号），`predict_target` 空 selected 保护在 `:1111`；回归脚本 `experiments/regression_crash_bloom.sh` | 主控跑 §2.3 验证清单并回填 |
| **P0-2** | 用最终二进制重建四项证据包 | 仓库归档矩阵与 HEAD 不一致，验收官无法复算 | **进行中** | 一键脚本 `scripts/run_final_acceptance_20261127.sh`（两模式四项、`--attempt-retries 1`、`--lock`、`--record`、provenance/SHA256SUMS）；骨架 `submission/final_acceptance_20261127/README.md` | 主控运行脚本、填表并生成新报告 |
| **P0-3** | 冻结现场配置与口径 | display / hybrid yaml / allow_fire / 权重路径任一不同都会改变成绩或启动失败 | **进行中** | 冻结项清单见 `submission/final_acceptance_20261127/README.md` §1；脚本把 HEAD + 输入 SHA-256 写入 `OUT/provenance.json`；W2 已让启动 stderr 打印生效参数 | 主控复测前确认并手抄哈希 |
| **P1-4** | 配置未生效项与双线漂移（C1–C5） | 已写入报告的"改动"实际未生效，答辩会被追问；B 线成绩不可比 | **已修复待验证**（C1–C4 由 W2 `2d6602d` 处置）；C5/C7/C8 余项**进行中** | C1–C8 逐条见 §3；`docs/hybrid_tracking_config.md` 已改为"当前事实 + 待验证项"；`configs/lesson05_tracking.yaml` 仅注释方式标注 C2/C8 | 主控按 §5 做 A/B 并回填 |
| **P1-5** | 旋转模型覆盖率 / 控制连续性 | 35 分权重最大可改进项（模型生效时命中 95%+，未生效 61–71%） | **待主控更新** | 由策略整改工作负责（单灯条部分观测、估计器鲁棒化、重捕不清 history 等） | 主控填 A/B 结果 |
| **P1-6** | 实时链路余量（processing p50 19–22 ms > 16.7 ms） | 丢帧 10–20%，旋转控制率仅 80%+ | **待主控更新** | 由策略/性能整改工作负责（发布移入处理器线程、mesh 精修降本、display=false 口径） | 主控填 A/B 结果；注意"不得降低 DPS"铁律 |
| **P2-7** | hybrid 尾延迟与可移植性 | hybrid 不是更高精度策略，且依赖 CUDA/权重，现场风险高 | **进行中** | `README.md` 环境要求已补 hybrid 依赖与仓库外权重；`docs/hybrid_tracking_config.md` §1.6 已澄清定位 | 正式计分用 opencv；hybrid 仅答辩/演示 |
| **P2-8** | 文档 / 证据一致性清理 | 过期注释与标题会误导现场操作 | **已修复待验证** | 本轮 `wt/docs` 改动清单见 §4；旧矩阵已加"历史快照，非最终"声明（数字未改） | 主控审查/合并后关闭 |
| **P2-9** | 方向 1/4 长期缺口（hybrid 数据迭代、EKF、每板半径、近远包线） | 对当前仿真器收益低，但答辩"下一步"需要 | **未开始** | 用 `--audit-capture-out` 生成带真值数据集微调 hybrid；近端包线做 mesh 精修门限适配 | 主控排期 |

## 2. P0 崩溃根因与修复验证（必须复测，验收前关闭）

### 2.1 根因（修复前 f03332a，报告 §7.1）

- 故障点：修复前 `src/lesson04_runtime.cpp:770` 的
  `PnpPose model_pose{selected->rotation_camera_object, selected->tvec_camera_m};`
  直接解引用 PnP 候选选择循环的产物 `selected`（W2 合入后该位置变成 :839-845 的 guard，
  deref 在 :846）。
- 触发条件：当所有候选都因 `!finite` / 非正深度 / 超出重投影门限被过滤时 `selected == nullptr`；
  实测 `vision.bloom_intensity=0.5` 100% 复现，7.5 m 远距与平移/混场长会话的退化帧也会触发。
- 现场证据：42 次计分窗口中 SIGSEGV 8 次、5 个会话；4 个 core 的 `#0` 均为同一指令、
  故障地址 0x38、rdx=0（空指针），见 `submission/final_acceptance_20261126/stability/core_backtraces.txt`
  与 `.../stability/crash_root_cause.md`。

### 2.2 修复（commit `93dd382`）

- `src/lesson04_runtime.cpp:839-845`（当前行号；修复前 :770 起）：`if (!selected)` →
  `diagnostic = "no feasible PnP candidate"`，记录观测后 `return miss(...)`，
  把崩溃降级为"本帧 miss / coast"；
- `src/lesson04_runtime.cpp:1111`：`predict_target` 增加 `!s.selected` 保护（同 commit）；
- 回归测试：`experiments/regression_crash_bloom.sh`（bloom=0.5、static+rotation、2 attempts，
  要求 runner 退出码 0 且 `run_summary.json` 的 `ok=true`、训练进程 returncode 全 0）。
- **回退方式**：该修复**刻意不做 YAML 开关**——它只在原本必然崩溃的路径上改变行为，
  正常场景路径不受影响；如需回退执行 `git revert 93dd382`（不推荐，回退即恢复 P0 风险）。

### 2.3 验证清单（主控执行，结果回填 §1 与本文件）

1. **编译 + 单测**（worktree 根目录）：
   ```bash
   set +u; source /opt/ros/humble/setup.bash; source simulation/install_interfaces/setup.bash; set -u
   cmake -S . -B build-wt -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
   cmake --build build-wt -j8 --target training && ctest --test-dir build-wt --output-on-failure
   ```
2. **bloom 回归**：`bash experiments/regression_crash_bloom.sh /tmp/rm_crash_regression_bloom`；
   期望退出码 0 且 stdout JSON 类似
   `{"ok": true, "runner_rc": 0, "training_returns": [], "attempts": 2, "restarts": 0}`，
   日志中无 `returncode=-11`。
3. **降级诊断核对**：bloom run 的 aim/trace 中出现 `no feasible PnP candidate`（而不是进程退出）；
   `run_summary.json` 的 `process_returns` 中 `training@*` 全为 0、`training_restarts` 为空。
4. **无退化 A/B**：用 `scripts/run_final_acceptance_20261127.sh` 跑官方四项，
   判据：各项 best DPS 不低于 11-26 同策略同项（对照 70.69 / 65.66，须在会话抽签方差内），
   且无新增 SIGSEGV；**P0 修复不允许降低 DPS/命中率/稳定性**。
   注意 W2/W6 改动：`target_filter/history/max_range` 在 opencv 线上等价于旧默认（2d6602d 说明），
   W6 近距离近似位姿回退默认 OFF，二者不改变现有行为；但 A/B 必须核对启动 stderr 的生效参数。
5. **归档**：将回归 `run_summary.json`、面板 PNG、日志（若有 core 连同回溯）放入
   `submission/final_acceptance_20261127/stability/`，并在验收报告中引用。

### 2.4 仍未覆盖 / 风险

- 报告建议的 **ASAN 构建一轮**尚未做，待主控决定是否在验收前安排（不影响当前 P0 修复结论）。
- 仿真器关闭时 SIGABRT（10/23 会话）是 Daedalus 已知行为，与本修复无关；仍需坚持
  "先 F9 导出分数，再关仿真器"的现场流程。
- 修复把崩溃降级为 miss/coast，极端退化帧仍可能短时无控制（fail-closed 设计如此），
  需在稳定性表中记录 `no feasible PnP candidate` 诊断计数，避免被误读为"瞄准失败"。

## 3. 配置 / 证据一致性缺陷 C1–C8（报告 §7.3）

| # | 问题 | 当前状态 | 实际处置 / 证据 | 待办 |
|---|---|---|---|---|
| C1 | `target_filter.*` 五项不被读取，`depth_sigma_mm=600` 无消费者 | **已修复待验证** | W2 `2d6602d`：`src/lesson04_runtime.cpp:485-507` 解析+校验，`:516` 启动打印生效值；opencv 值=旧默认（行为不变），hybrid depth 600 首次真正生效 | hybrid depth 600 vs 350 A/B（§5-3） |
| C2 | `sinusoid_window_ms` 2.0/2.6 被 `history_s=1.6` 截断 | **已修复待验证**（机制） | W2 `2d6602d`：`motion_model.history_ms` 可配（`src/lesson04_runtime.cpp:326-330`），默认 1600 保持现行为；本分支在 `configs/lesson05_tracking.yaml` 做"已知问题"注释与 A/B 指引 | `history_ms=2600 vs 1600` A/B（§5-4），结果回填本表 |
| C3 | `max_target_range_m` 只有声明/YAML，无实现 | **已修复待验证** | W2 `2d6602d`：解析校验 `:509-515`，观测门限 `:889-892`（diagnostic `observation beyond max target range`）；8.0 m 对 3–6 m 无影响 | A/B 确认 3–6 m 无变化（§5-5）；验收报告可删除"未实现"表述 |
| C4 | hybrid yaml `coast_static_ms` 重复定义（250 与 100） | **已修复待验证** | W2 `2d6602d`：删除重复 key，显式保留 250（历史实际生效值）；两线 coast_static 仍为 250/100 | 确认 hybrid 基线用 250 还是与主 yaml 对齐 |
| C5 | hybrid 与 opencv 配置漂移（max_error 60 vs 80、缺 sinusoid_window 等） | **进行中** | hybrid yaml 仍缺 `sinusoid_window_ms`，`max_error_mm` 60/80 未同步（round20 证明 60 会退化）；depth 600 已生效但无 A/B。差异表见 `docs/hybrid_tracking_config.md` §1.4 | 同步双线配置或删除 hybrid yaml；bench/run_assessment 按线传 yaml 并记录解析后哈希 |
| C6 | 归档证据滞后：round13/14/16 matrix 标题与 HEAD 不一致 | **进行中** | `submission/round14_20261126/matrix.md`、`round16_20261126/matrix.md` 已加"历史快照，非最终"声明（数字未改） | 以 11-27 冻结复测包替代；round13 是否加声明由主控定 |
| C7 | `display=true` 使 T3 优化不生效，Round 22 数字无法定位 | **未开始** | 未处置（属策略/口径整改） | 主控评估 `display=false` 计分口径并 A/B（不得降 DPS） |
| C8 | `aim_vertical_bias_mm=32`、`aim_lead_bias_ms=45` 是会话标定常数 | **进行中** | W2 `2d6602d`：启动 stderr 打印 aim 生效参数（`src/lesson04_runtime.cpp:529-536`）；本分支仅注释更正 `aim_lead_bias_ms` 符号/物理（+45=多给，补偿 image_age 低估/链路延迟，`lessons/lesson05_aiming.cpp:129`） | 报告写明标定条件；换机/换曝光重标定 |

## 4. 本轮 W8 文档 / 证据一致性改动（`wt/docs` 分支）

| 文件 | 改动 | 依据 |
|---|---|---|
| `docs/hybrid_tracking_config.md` | 重写为"当前事实（含 W2 2d6602d 后的接线状态）+ 待验证项 + 历史记录" | 报告 §7.3 C1/C4/C5；审计 §3.2/§4；W2 提交说明 |
| `README.md` | "环境要求"补 hybrid 的 CUDA/torch/ultralytics/Python 依赖与仓库外权重路径 | 报告 §7.2/§7.3 C5；审计 §3.4 |
| `configs/lesson05_tracking.yaml` | **仅注释**：`aim_lead_bias_ms` 符号/物理描述更正；`sinusoid_window_ms` 加"已知问题"标注（机制已由 W2 修复、A/B 待做）。YAML 解析值与修改前完全一致 | 报告 C2/C8；`lessons/lesson05_aiming.cpp:129`；`include/motion_predictor.hpp:81` |
| `submission/round14_20261126/matrix.md`、`submission/round16_20261126/matrix.md` | 标题下加"历史快照，非最终，以 final_acceptance 为准"显著声明；历史数字未改 | 报告 §7.2/C6；任务 A4 |
| `docs/dual_line_assessment.md` | 末尾追加 2026-11-26 现场复测结果与报告/证据包/状态表链接 | 任务 A5 |
| `submission/final_acceptance_20261127/README.md` | 冻结复测证据包骨架（冻结表、四项矩阵、环境/距离、稳定性、P0 验证、哈希说明；空表留主控填） | 任务 B |
| `scripts/run_final_acceptance_20261127.sh` | 一键两模式四项复测：2×20 s、near/far/motion 三会话、`--attempt-retries 1`、`--lock`、`--record`、provenance + SHA256SUMS | 任务 C |
| `docs/fix_status_20261127.md` | 本表 | 任务 D |

说明：本分支基于 `9fa2f9b` rebase；W2 `2d6602d` 与 W6 `9fa2f9b` 的代码/配置改动不在本补丁内，
本表只引用其行号与状态。

## 5. 建议 A/B 计划（主控执行，结果回填本表；全部需保持"不降低 DPS/命中率/稳定性"）

| # | A/B | 变量与协议 | 通过判据 | 回填位置 |
|---|---|---|---|---|
| 1 | **P0 修复无退化** | 正常场景官方四项 2×20 s（`scripts/run_final_acceptance_20261127.sh`） | 每项 best DPS 不低于 11-26 同策略同项（opencv 70.69 / hybrid 65.66 的会话抽签方差内）；无 SIGSEGV/重启 | §1 P0-1 |
| 2 | **bloom 回归** | `experiments/regression_crash_bloom.sh`（bloom=0.5，static+rotation，2 attempts） | 退出码 0、2/2 attempt 有效、`training_returns=[]`、诊断 `no feasible PnP candidate`、无 SIGSEGV | 复测包 `stability/` |
| 3 | **hybrid depth 600** | hybrid 线，`--tracking` hybrid yaml vs 主 yaml（其余参数/二进制相同），2×20 s × near/far/translation/rotation | 平移/远静止不劣化且差异可归因；opencv 线不受影响；记录启动 stderr 生效参数 | §3 C1 |
| 4 | **history_ms 2600** | 主 yaml：`history_ms: 2600` vs 1600，平移 4.5 m 2×20 s | 平移 best/mean DPS、命中率不劣于 1600；若退化则保持 1600，并把 f03332a 的 2.6 s 收益判定为噪声 | §3 C2 |
| 5 | **max_target_range 8.0** | 主 yaml 保持 8.0 vs 关闭门限（仅用于证明 3–6 m 无影响） | 官方四项与基线一致；3–6 m 无 "observation beyond max target range" 误杀 | §3 C3 |

回退方式（全部为配置级，改回即恢复）：hybrid A/B 用 `--tracking configs/lesson05_tracking.yaml`
切回主 yaml；`history_ms` 改回 1600；`max_target_range_m` 保持 8.0（门限在 >8 m 才触发）；
P0 修复无开关（`git revert 93dd382` 为唯一回退，不推荐）。

## 6. 未完成 / 不确定项

1. P1-5、P1-6、P2-9 等策略项的实际状态与 A/B 数字需主控填写；本表不预填未实测数据。
2. 2026-11-27 官方四项数值、冻结二进制/配置哈希、证据包表格均未产生——本任务明确禁止跑
   仿真器/GPU 闭环，须由主控统一执行。
3. hybrid 权重、CUDA Python 路径为仓库外依赖，需现场自备并在冻结表记录 SHA-256。
4. 本文件引用的 `docs/strategy_audit.md`、`docs/final_acceptance_report_20261126.md` 目前在主检出
   尚未提交（untracked），需主控纳入同一验收提交，否则链接在干净 checkout 中会断。
5. 是否需要把 round13 的归档 matrix 也加"历史快照"声明（报告 C6 提到 round13/14/16），本轮任务
   只要求 round14/16，待主控确认。
6. hybrid 专用 yaml 的去留（C5）与两线 `coast_static_ms` 250/100 的选择，需在 A/B 后由主控决定。

---

# 6. 2026-11-27 A/B 执行结果与状态更新（主控回填）

> 完整 A/B 数据见 [fix_ab_results_20261127.md](fix_ab_results_20261127.md)。最终候选二进制
> /tmp/training_final_r1（commit e1f7c5e 集成构建，SHA-256 d70b2bc5f…）。以下状态已据此更新。

| 编号 | 更新后状态 | 依据 |
|---|---|---|
| P0-1 | **已修复并验证（关闭）** | 93dd382 null guard；bloom 回归在最终构建通过（ok=true、2/2 attempts、training_returns=[]、无 -11）；最终矩阵 8 会话 0 崩溃 |
| P0-2 | **已完成** | final_matrix 8 会话（两模式×四项，default 配置，2 attempts）证据包见 submission/final_acceptance_20261127/ |
| P0-3 | **已完成** | 冻结表（HEAD e1f7c5e 之后 + 二进制/配置哈希）见 evidence README；启动 stderr 打印生效参数 |
| P1-4 | **已修复并验证** | W2：target_filter/history_ms/max_target_range 接线（opencv 默认行为不变）；depth 600 A/B 否决，回退 350（48cfa08）；hybrid yaml 已对齐 W5 键 |
| P1-5 | **已改进并验证** | W5：rotation_used 51–56%→76–79%，旋转 mean DPS +6.9、命中 +6.8pt，平移负向通过；默认已采纳（2edf543） |
| P1-6 | **已改进并验证** | W3b：completion-wake + 输入帧 republish 后 near/trans/rot 不降：near 90.68 vs 90.89、trans 82.23 vs 79.75、rot 55.15 vs 53.89；result_age p99 全项下降 18–95ms。mesh10 因旋转 −5.9 被否决 |
| P2-7 | **已改进并验证** | W4 hybrid 异步分类：hybrid 远静止 88.65 vs 86.21、平移 82.73 vs 80.96、旋转 51.41 vs 48.70（async vs sync）；depth 600 否决；hybrid 仍不用于正式计分 |
| P2-8 | **已完成** | W8 文档/证据清理已合并（e5aff98）；历史矩阵加"快照"声明 |
| P2-9 | **部分完成/明确取舍** | 近远包线：W6 fallback 可选（默认关；本轮 2 m 在最终构建上 off/on 均 100%，不采纳默认开启）；hybrid 数据重训/EKF/每板半径不做（无收益证据/风险高），答辩说明依据 |

## 6.1 最终官方四项（2026-11-27，default 配置，2×20 s，best of 2）

见 [fix_ab_results_20261127.md](fix_ab_results_20261127.md) §9 与冻结包 final_matrix 证据。

## 6.2 被数据否决/回退的改动（保留代码与开关，默认关闭）

1. W3 arm1"每结果单发"发布：near DPS 86.92 vs 90.89（消息间隔量化→发射少 5%）；默认改为 republish。
2. mesh_refine_max_iterations=10：平移 +4.5 但旋转 −5.9（35 分权重项回退），默认保持 20。
3. hybrid depth_sigma=600：接线后实测无收益（far 87.45 vs 88.65、trans 82.20 vs 82.73），回退 350。
4. W6 近距离近似位姿 fallback：最终构建 2 m off/on 均 100%（0 发射问题未复现），默认保持 OFF，作为 2.5 m 内退化场景的现场应急开关。
