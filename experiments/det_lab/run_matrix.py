"""det-lab 变体矩阵：对四场景 × 各开关跑离线检测 + 评测，输出 before/after 表。

用法：
  python3 experiments/det_lab/run_matrix.py [--scenes rotation,translation,static_near,static_far]
      [--variants base,split,local,pair,split+pair] [--limit N]

每个变体通过环境变量控制 production 代码路径（默认全关 = 旧行为）：
  RM_SPLIT_MERGED=1    A 粘连灯条分割（v2；RM_SPLIT_MERGED_V2=0 回退 v1）
  RM_LOCAL_THRESHOLD=1 B 局部对比度自适应阈值
  RM_PAIR_GLOBAL=1     D 全局最优配对
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
LAB = REPO / "build-det-lab" / "det_replay"
DATASETS = Path("/tmp/rm-gtds")
RUNS = Path("/tmp/det_lab_runs")

VARIANTS = {
    "base": {},
    "split": {"RM_SPLIT_MERGED": "1"},
    "split_v1": {"RM_SPLIT_MERGED": "1", "RM_SPLIT_MERGED_V2": "0"},
    "local": {"RM_LOCAL_THRESHOLD": "1"},
    "pair": {"RM_PAIR_GLOBAL": "1"},
    "split+pair": {"RM_SPLIT_MERGED": "1", "RM_PAIR_GLOBAL": "1"},
    "split+local+pair": {"RM_SPLIT_MERGED": "1", "RM_LOCAL_THRESHOLD": "1",
                         "RM_PAIR_GLOBAL": "1"},
    "local+pair": {"RM_LOCAL_THRESHOLD": "1", "RM_PAIR_GLOBAL": "1"},
    "bfast": {"RM_LOCAL_THRESHOLD_FAST": "1"},
    "bfast+pair": {"RM_LOCAL_THRESHOLD_FAST": "1", "RM_PAIR_GLOBAL": "1"},
}


def run_variant(scene, variant, extra_env, limit=0):
    dataset = DATASETS / scene
    if not dataset.exists():
        return None
    out_jsonl = RUNS / f"{variant}_{scene}.jsonl"
    out_metrics = RUNS / f"{variant}_{scene}.json"
    if not out_jsonl.exists() or limit:
        env = dict(os.environ)
        env.update(extra_env)
        env["RM_CONFIG"] = str(dataset / "simulation.yaml")
        cmd = [str(LAB), "--dataset", str(dataset), "--out", str(out_jsonl),
               "--quiet"]
        if limit:
            cmd += ["--limit", str(limit)]
        subprocess.run(cmd, check=True, env=env)
    cmd = [sys.executable, str(HERE / "eval_detection.py"), "--dataset", str(dataset),
           "--detections", str(out_jsonl), "--out", str(out_metrics),
           "--label", f"{variant}/{scene}"]
    subprocess.run(cmd, check=True)
    return json.loads(out_metrics.read_text())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenes", default="rotation,translation,static_near,static_far")
    parser.add_argument("--variants", default="base,split,local,pair,split+pair")
    parser.add_argument("--limit", type=int, default=0)
    args = parser.parse_args()
    RUNS.mkdir(parents=True, exist_ok=True)
    scenes = [s for s in args.scenes.split(",") if s]
    variants = [v for v in args.variants.split(",") if v]
    table = {}
    for variant in variants:
        env = VARIANTS.get(variant)
        if env is None:
            raise SystemExit(f"unknown variant {variant}")
        for scene in scenes:
            metrics = run_variant(scene, variant, env, limit=args.limit)
            if metrics is None:
                print(f"skip {scene}: no dataset")
                continue
            table.setdefault(variant, {})[scene] = metrics
    out = RUNS / "matrix.json"
    out.write_text(json.dumps(table, indent=1))
    print("\n=== before/after 汇总（coverage / primary_recall / corner_p50 / fp_rate） ===")
    header = ["scene"] + variants
    print("| " + " | ".join(header) + " |")
    print("|" + "---|" * len(header))
    for scene in scenes:
        row = [scene]
        for variant in variants:
            m = table.get(variant, {}).get(scene)
            if not m:
                row.append("-")
                continue
            row.append(f"{m['frame_coverage']*100:.1f}% / "
                       f"{m['primary_recall']*100:.1f}% / "
                       f"{m['corner_error'].get('p50', float('nan')):.2f}px / "
                       f"{m['fp_rate']*100:.2f}%")
        print("| " + " | ".join(row) + " |")
    print("\n写入", out)


if __name__ == "__main__":
    main()
