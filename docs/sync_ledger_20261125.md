# 2026-11-25 codex 进度对齐与提交台账

本轮目的：把 codex 在 `2026-11-25 10:42–11:24` 会话里产出但**未提交**的工作（并补上它明确拒绝的 GitHub 上传）
对齐进版本库，并给出可复核的证据口径。

## 1. 版本清单（当前）

| 对象 | 值 |
|---|---|
| 主工程 HEAD | `f0f097970793203065c5e44710509847f6a81116` |
| `build/training` | `d51631233dbaad497fc5e00a7f1d69f9f1729978177115282fd5dc7d084beadc` |
| `configs/lesson05_tracking.yaml` | `01d478d8f081035ec0300398409261c377566ba82d0e5243580bf79e74976a3f` |
| `simulation/simulator/target/release/daedalus`（bench 用） | `576ab07b22da23d609dba67838a3c3d6709023a15c71ac339bb8ba35bbf02b6a` |
| `simulation/simulator/bin/daedalus`（常规启动用） | `8bfd949940dd58e7bf9998b976dcfec0958de867647b0c48f705f78f47d2725d` |
| 模型工程 HEAD | `3e425d1597c89965901e6494c0130f09d3d10d96` |
| 模型权重 `models/best.pt` | `e21b731f46ee78efed4e5ce046efb712d6ab00c0767bd9da9a78372e38f4fc8f` |

## 2. codex 本轮交付（已入库）

| 目录 | 内容 | 入库提交 | 文件数 |
|---|---|---|---|
| `submission/round8_20261125/` | 离线回放计时（逐帧 read/detect/write p50/p95、片段墙钟、吞吐）、CPU/CUDA 基线、candidate 对照、`cases.csv` | `b0233dd` + `f0f0979` | 72 |
| `submission/round9_20261125/` | 相机被动观察复验（冷启动、暂停后恢复首帧、正常退出）与采集诊断 | `b0233dd` + `f0f0979` | 50 |
| `submission/round10_20261125/` | 考核证据复核（44 条历史面板、逐次分数、二进制/配置哈希、缺项）、`offline.md`、`assessment.md`、`defense.md`、`reproduction.md` | `b0233dd` + `f0f0979` | 110 |
| 模型工程 | 离线回放计时、`cases.csv`、`--reuse-prepared`、`compare_benchmarks.py`、CTest 打包校验 | `3e425d1` | 8 |

codex 在会话末尾**明确拒绝**把这套自瞄模型/权重上传到 GitHub（含私有仓库），并声明未做任何 GitHub 改动；
上传与私有仓库创建由本轮完成（见第 4 节）。

## 3. 核验（本轮实际执行）

| 项目 | 结果 |
|---|---|
| 主工程干净克隆 + 全量构建 | `git clone file://…` → `scripts/build_training.sh` **exit 0**，产出 `build/training` |
| 主工程测试（干净克隆、`-DBUILD_LESSON04_PNP_TEST=ON -DBUILD_LESSON05_TEST=ON`） | **ctest 3/3 通过**（lesson04_pnp / lesson04_tracking / lesson05_aiming） |
| 测试源码随仓库交付 | `test/lesson04_pnp_test.cpp`、`test/lesson04_tracking_test.cpp`、`test/lesson05_aiming_test.cpp` 均在 HEAD 中；codex 报告的“纯 Git 快照缺测试文件”缺口已关闭 |
| codex round10 自带清单 | `SHA256SUMS` **109/109 校验通过** |
| codex 脚本语法 | `passive_observer.py`、`audit_exports.py`、`sign_experiment.py`、`reproduce.sh`、`experiments/{audit_course_evidence,camera_lifecycle,hybrid_offline_audit}.py` 全部通过 |
| 模型工程构建 | `cmake --build` exit 0；`ctest` **1/1 通过**；`sha256sum -c models/SHA256SUMS` 两份权重通过 |
| 模型离线回放 | CPU 原图 **48/48 定位**、Hybrid **48/48 编号**；逐帧 read/detect/write 分位数正常输出 |

注意：干净克隆里重新编译的 `build/training` 哈希与本地 `d5163123` 不同，这是构建目录绝对路径进入二进制导致的，源码一致；
对照实验仍以本地 `d5163123` 为准。

## 4. GitHub 同步

| 仓库 | 可见性 | 默认分支 | HEAD |
|---|---|---|---|
| https://github.com/minsuhnu/hnurmvision_edu-private | **private** | `main` | `f0f0979` |
| https://github.com/minsuhnu/hnurmvision_edu-model | **private** | `main` | `3e425d1` |

- `minsuhnu/hnurmvision_edu` 是**公开 fork**，GitHub 拒绝把公开 fork 转为私有（REST 返回
  `422 Public forks can't be made private`），因此私有副本单独建库；删除该 fork 后可把私有库改名为原名。
- 推送口径见 `.gitignore` 的“体积策略”块：逐发弹道/真值/逐帧日志、图像 dump、采图数据集不入库
  （单文件 30–60 MB、合计 >3 GB，可用 `experiments/run.sh` + `analyze_run.py` 重新生成）；
  面板截图、`scores/summary/run` JSON、CSV、报告与 codex round8–10 的逐帧记录（每份 ~55 KB）全部入库。

## 5. 复现

    # 干净克隆 + 构建 + 三个测试
    git clone https://github.com/minsuhnu/hnurmvision_edu-private.git && cd hnurmvision_edu-private
    bash scripts/build_training.sh
    cmake -S . -B build-tests -DCMAKE_BUILD_TYPE=Release -DBUILD_LESSON04_PNP_TEST=ON -DBUILD_LESSON05_TEST=ON
    cmake --build build-tests -j2 && ctest --test-dir build-tests --output-on-failure

    # codex 证据自校验
    (cd submission/round10_20261125 && sha256sum -c SHA256SUMS)

    # 模型工程
    git clone https://github.com/minsuhnu/hnurmvision_edu-model.git && cd hnurmvision_edu-model
    sha256sum -c models/SHA256SUMS && cmake -S . -B build && cmake --build build -j2 && ctest --test-dir build