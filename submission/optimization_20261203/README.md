# 优化证据归档（2026-12-03）

本目录保存 2026-12-03 "继续提升 DPS" 实验中所有 A/B 的原始报告（ab_eval 生成，未修改）。

## 12-03 白天：coast_static 400 与正弦模型优先

| 文件 | 内容 | 结论 |
|---|---|---|
| ab_far_strong.md | A far 强光，coast_static 250/400 | 中性/负向 |
| ab_cs_hyb_far.md | B far 强光，coast_static 400 | 小正样本少，未采纳 |
| ab_cs_a_far.md / ab_cs_a_near.md | A far/near，coast 400 | 中性（PASS） |
| ab_cs_a_trans.md | A translation，coast 400（1 round） | 表面 +3.95，复核后证伪 |
| ab_cs_confirm_trans.md | A translation，coast 400（2 rounds 复核） | REGRESS（−1.01 mean） |
| ab_cs_a_rot.md / ab_cs_confirm_rot.md | A rotation，coast 400 | 中性，命中率略降 |
| ab_sine_trans.md | 正弦模型优先 | REGRESS（−2.98） |

## 12-03 深夜：网格精修迭代 10→8/6（延迟优化）

| 文件 | 内容 | 结论 |
|---|---|---|
| ab_mesh.md | 首轮 rotation m8/m6 | m6 表面 +1.74 |
| ab_m6_rot.md | rotation 2 rounds | 中性（−0.09） |
| ab_m6_rot3.md | rotation 第 3 轮复核 | **REGRESS（−1.77，命中率 −0.8pt）** |
| ab_m6_trans.md | translation 2 rounds | +1.35 mean / 命中 +1.1pt |
| ab_m6_near.md / ab_m6_near2.md | near | 中性 |
| ab_m6_far.md | far | +0.47 |

**结论：网格迭代 6 对平移有帮助，但对旋转（权重 35%）有确定性回退 → 不采纳，配置保持 10。**
最终只保留 12-02 的旋转补丁（`src/lesson04_runtime.cpp`，见仓库根 `20261202_rot_assoc_keep.patch`）。

完整结论与上限推导见 `../20261203_DPS优化终局结论.md`；官方规则与全网检索结论见该文件"三·补"节。
