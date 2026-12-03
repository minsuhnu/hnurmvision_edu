# 答辩交付包说明（2026-12-03）

本目录是 RoboMaster 第二阶段自瞄项目答辩/学习材料的最终交付包，包含 Word 文档、PDF、交互式 HTML、图表源码与 12-02 实测证据压缩包。

## 1. 主交付物

| 文件 | 内容 | 建议用途 |
|---|---|---|
| **RoboMaster自瞄系统全解析_答辩文档.docx** | 12 章、86 页（含封面，正文 85 页）、约 7.3 万字（含表格），含封面、静态目录、11 张图、140 张表 | 答辩前精读、打印、现场速查 |
| **RoboMaster自瞄系统全解析_答辩文档.pdf** | 与 DOCX 同版的 PDF | 手机/平板阅读、发给老师 |
| **RoboMaster自瞄系统交互学习手册.html** | 单文件离线交互手册（12 个 section、知识地图、DPS 计算器、6 个动手实验室、36 道自测、56 张闪卡、72 条术语、进度记录、演示计时器） | 边学边练、答辩前自测 |
| **evidence_20261202.tar.gz** | 12-02 live 复测与 Q 层 A/B 的 run_summary/aim.jsonl/provenance/AB_REPORT + SHA256SUMS（已剔除大体积 hits/gt 日志） | 现场被要求核对数据时使用 |

## 2. 辅助目录

- `figures/`：Word/HTML 使用的 10 张图（PNG，可单独用于 PPT）。
- `research/`：4 份研究底稿（课程知识、模型算法、性能数据、答辩问答），写文档时的可核查来源。
- `build/`：DOCX 生成脚本（Markdown → python-docx）、静态目录构建脚本、图表脚本、TOC 中间文件。
- `../docs/`、`../submission/`：仓库原有报告与证据包，未改动。

## 3. 数据口径（重要）

- 模型 A 官方清洁批次：**87.1–88.6**（88.59/87.11/88.61）；12-02 live **88.61**（近 90.89 / 远 90.90 / 平移 89.41 / 旋转 85.43）。
- 模型 B：完整批 **85.36**、live **86.97**（近 91.40 / 远 90.90 / 平移 89.40 / 旋转 80.47）。
- 12-02 评估报告摘要的 A 87.6–88.6 / B 86.9–87.0 含跨轮拼装；本包采用按原始 `run_summary.json` 复核后的清洁口径，详见 Word 第七章。
- Q 层旋转补丁（已冻结于 final-20261203）：旋转 A 89.41 best / 89.03 mean（+4.97 mean），B +2.02 mean；2 rounds x 2 attempts 配对 A/B 与负向对照均已完成，见 submission/optimization_20261203/ 与 FINAL_RELEASE.md。
- 所有 DPS 均为面板原始值，不是百分制分数；正式分 = Σ wᵢ·min(DPSᵢ/P90ᵢ,1)，P90 由同场决定。

## 4. 重建 Word（可选）

```bash
cd /home/minsu/RM/hnurmvision_edu
# 依赖：python-docx（本包使用 /tmp/aim_doc/pylibs；重装：pip install --target /tmp/aim_doc/pylibs python-docx）
python3 deliverables/build/make_cover.py          # 封面
python3 deliverables/build/make_figures.py        # 架构/坐标/检测/双模型/旋转图
python3 deliverables/build/make_figures_fix2.py   # 修正版架构/检测图
python3 deliverables/build/make_data_figures.py   # DPS/延迟/失分图
python3 deliverables/build/make_nn_fig.py         # 网络契约图
python3 deliverables/build/build_final.py         # 两遍构建 + 静态目录 + 总页数
```

## 5. 使用建议

- 先读 Word「写在前面」与第十章「答辩速查卡」，再用 HTML 做自测与动手实验。
- 答辩前 1 小时：HTML 闪卡 45 张 + 选择题 30 题 + Word 第十章 30 问。
- 现场被追问数据：先报清洁口径，再解释报告摘要的拼装问题；不要报正式分/排名。