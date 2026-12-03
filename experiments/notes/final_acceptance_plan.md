# 最终验收证据计划（草案，待 lead 确认）

目标：考核（2026-12-05/06）前留下**同一口径、可复现**的完整证据：3m 三场景、静止近/远、平移中、旋转中，
以及 opencv vs hybrid 后端对照。所有 run 用集成后的主线二进制 + 冻结配置快照，bench `--lock` 串行。

## 0. 前置条件（lead 提供/确认）

- [ ] 最终训练二进制路径 + sha256（主线集成 far 的 c2g 外参 + nn 的 hybrid 改动后重新构建并冻结）
- [ ] 冻结目录：`/home/minsu/RM/frozen/final_<YYYYMMDD_HHMM>/`（training + configs 快照 + SHA256SUMS），
      由 lead 或我用 `experiments/make_work_copy.sh` 之外的方式打包；基线矩阵继续引用 2026-11-24 的冻结副本做「旧 vs 新」对照
- [ ] 确认最终场景矩阵（下表为建议；考核规则：静止近/远各 20 分、平移中 25、旋转中 35，每项 2 次取较高）
- [ ] hybrid 是否进入最终演示：需要 CUDA pose worker 环境（`/home/minsu/miniforge3/envs/rm-vision/bin/python` +
      权重 `/home/minsu/RM/week3/week3_submission/03_improved_pose/weights/best.pt`），并接受其 ~40fps/更高时延
- [ ] 最终证据目录位置（建议 `experiments/final_<YYYYMMDD>/`；是否允许拷入 `submission/` 由 lead 决定）

## 1. 建议条件矩阵（每条件 2 attempts ×20s，关键条件 2 sessions）

| # | 条件 | 场景 | 距离 | sim 覆盖 | 检测后端 | sessions | 说明 |
|---|---|---|---|---|---|---|---|
| 1 | 3m static | static | 3.0m | 默认 | opencv | 2 | 考核「静止近」 |
| 2 | 3m translation | translation | 3.0m | 默认 | opencv | 2 | 考核「平移中」 |
| 3 | 3m rotation | rotation | 3.0m | 默认 | opencv | 2 | 考核「旋转中」；重点项，2 session 判方差 |
| 4 | 4.5m static | static | 4.5m | `--sim-set training.targets_x=-6.5` | opencv | 1 | 远距离验证 |
| 5 | 6m static | static | 6.0m | `--sim-set training.targets_x=-5.0` | opencv | 1 | 考核「静止远」；灯条 ~13px，风险项 |
| 6 | 4.5m rotation | rotation | 4.5m | `--sim-set training.targets_x=-6.5` | opencv | 1 | 远距离+旋转叠加 |
| 7 | 3m hybrid 对照 | static,translation,rotation | 3.0m | 默认 | hybrid | 1 | 后端对照（仅当 nn 达标）；与 #1-3 同配置 |
| 8 | 4.5m hybrid（可选） | static | 4.5m | `--sim-set training.targets_x=-6.5` | hybrid | 1 | 远距离后端对照 |

说明：#1-3 拆成两个 session（`3m_a`、`3m_b`，各跑三场景），复现方/报告用跨 session 方差；
#4-6 每条件单独 session；#7 需要一个 session 跑三场景（hybrid 权重/path 由 nn 提供并记 sha256）。

## 2. 命令模板

```bash
# 通用：新目录必须不存在；所有 run 必须 --lock；--images 仅对重点条件开（每 session ~250MB）
bash experiments/run.sh   --out experiments/final_<ts>/runs/<tag>   --scenes static,translation,rotation   --seconds 20 --attempts 2   --binary /home/minsu/RM/frozen/final_<ts>/training   --tracking /home/minsu/RM/frozen/final_<ts>/configs/lesson05_tracking.yaml   --sim-yaml /home/minsu/RM/frozen/final_<ts>/configs/simulation.yaml   --lock [--images] [--record] [--detector hybrid]

# 远距离：追加
--sim-set training.targets_x=-6.5   # 4.5m
--sim-set training.targets_x=-5.0   # 6m
```

## 3. 每个 run 的产物（bench 自动）

- `<scene>_<attempt>_panel.png`：计分面板截图（证据图，报告直接引用）
- `<scene>_<attempt>_scores.json / _timing.json`：面板导出 + 单调时钟窗口
- `aim/detections/io/timing/gt/hits.jsonl`：逐帧/逐发原始日志（analyze 的输入）
- `run.json / run_summary.json / provenance.json`：动作、进程返回码、输入 sha256、失败
- 可选 `--record`：`<scene>_<attempt>.mp4`（H.264，X11 真实窗口像素）

## 4. 分析与报告生成

```bash
python3 experiments/analyze_run.py experiments/final_<ts>/runs/<tag>          # 每 run summary.json/md
python3 experiments/baseline_table.py experiments/final_<ts>/<group_dir>      # 同组多 session matrix.md
python3 experiments/analyze_run.py --compare RUN_OLD RUN_NEW --labels 旧,新 --out ...  # 前后对照
```

报告表（每次汇总都要含，按 lead 要求）：
1. 每 attempt：shots/hits/acc%/DPS/上界DPS/off/test_s/**can_fire%/shots per second(launch/s)**/control%/观测%/
   TRACK%/TEMP_LOST%/proc p50/p95/age p50/p95/det均值/overwritten。
2. 每场景：DPS best/mean±std、acc best/mean±std、上界DPS、含QF命中率、control%、reacq、hits/shots。
3. 弹道：Armor/Body/Env/QF/Expired、QF 可转化、归零上界命中、近失/擦边/远失。
4. 开火门控：can_control/can_fire、拒绝原因（settled 子项近似）、推定容差。
5. 重复性：跨 session best DPS/acc ± std；单轮 DPS 不作结论。
6. 所有图：每 attempt 面板 PNG；关键场景可选 mp4；provenance sha256 表。

## 5. 时间与预算（所有条件串行）

| 条件 | 估时/run | 备注 |
|---|---|---|
| 3 场景×2 attempts×20s | ~5 min | session A/B 共 ~10 min |
| 单场景×2 attempts×20s | ~3 min | 远距离 3 条件 ~9 min |
| hybrid 三场景 | ~6-8 min | 首次含 CUDA worker 启动 |
| 录屏 | 每 attempt +几 MB | 只在 #3/#6 开 |
合计一次性全跑约 30-40 min（不含排队）。加 2 次重跑余量 < 2h。

## 6. 验收前检查清单

- [ ] 冻结二进制/configs 的 sha256 与 final report 中的一致
- [ ] 每场景/距离 off_target = 0；无 crash 未记录；run_summary ok
- [ ] 每 attempt 有面板截图；scores test_seconds ≈ 20
- [ ] 报告明确区分：仿真 vs 被动回放 vs 数值单测；GT 只用于评估；QF 上界是推断
- [ ] 失败/回退实验保留在 evidence 索引（full_new03、new02 伪配对等）
