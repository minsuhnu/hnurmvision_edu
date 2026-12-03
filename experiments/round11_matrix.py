#!/usr/bin/env python3
"""Summarize the four official assessment items from bench.py run directories.

The official rule takes the better of two 20 s attempts.  This tool also reports the
mean so a lucky single attempt cannot masquerade as a robust improvement.
"""
import argparse
import json
from pathlib import Path

MODES = ("opencv", "hybrid")
PHASES = ("near", "far", "motion")
ITEMS = {
    "near": ("static", "静止 3 m"),
    "far": ("static", "静止 6 m"),
    "motion_translation": ("translation", "平移 4.5 m"),
    "motion_rotation": ("rotation", "旋转 4.5 m"),
}
WEIGHTS = {"near": 20, "far": 20, "motion_translation": 25, "motion_rotation": 35}


def load_run(root, mode, phase):
    payload = json.loads((Path(root) / f"{mode}_{phase}" / "run_summary.json").read_text())
    if not payload.get("ok"):
        raise SystemExit(f"incomplete run: {root}/{mode}_{phase}")
    return payload["scores"]


def summarize(scores, phase):
    if phase == "motion":
        groups = {"motion_translation": ["translation_1", "translation_2"],
                  "motion_rotation": ["rotation_1", "rotation_2"]}
    else:
        groups = {phase: [f"static_1", f"static_2"]}
    out = {}
    for item, keys in groups.items():
        rows = [scores[k] for k in keys]
        dps = [r["dps"] for r in rows]
        acc = [r["accuracy_percent"] for r in rows]
        out[item] = {
            "attempts": rows,
            "dps_best": max(dps),
            "dps_mean": sum(dps) / len(dps),
            "acc_best": max(acc),
            "acc_mean": sum(acc) / len(acc),
            "shots": sum(r["shots"] for r in rows),
            "hits": sum(r["hits"] for r in rows),
            "seconds": sum(r["test_seconds"] for r in rows),
        }
    return out


def mode_summary(root, mode):
    out = {}
    for phase in PHASES:
        out.update(summarize(load_run(root, mode, phase), phase))
    out["weighted_best_dps"] = sum(
        out[item]["dps_best"] * weight for item, weight in WEIGHTS.items()) / 100.0
    out["weighted_mean_dps"] = sum(
        out[item]["dps_mean"] * weight for item, weight in WEIGHTS.items()) / 100.0
    return out


def fmt(value):
    return f"{value:.2f}"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--baseline", required=True)
    parser.add_argument("--final", required=True)
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    baseline = {mode: mode_summary(args.baseline, mode) for mode in MODES}
    final = {mode: mode_summary(args.final, mode) for mode in MODES}
    result = {"baseline": baseline, "final": final,
              "delta": {mode: {
                  item: {
                      "dps_best": final[mode][item]["dps_best"] - baseline[mode][item]["dps_best"],
                      "dps_mean": final[mode][item]["dps_mean"] - baseline[mode][item]["dps_mean"],
                      "acc_best": final[mode][item]["acc_best"] - baseline[mode][item]["acc_best"],
                  } for item in ITEMS
              } | {"weighted_best_dps": final[mode]["weighted_best_dps"] -
                   baseline[mode]["weighted_best_dps"],
                   "weighted_mean_dps": final[mode]["weighted_mean_dps"] -
                   baseline[mode]["weighted_mean_dps"]}
              for mode in MODES}}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.with_suffix(".json").write_text(json.dumps(result, indent=2, ensure_ascii=False))
    lines = ["# Round 11 官方四项矩阵", "",
             "每项两次 20 s，按考核规则取较高值；均值用于看稳定性。", ""]
    for mode in MODES:
        lines += [f"## {mode}", "",
                  "| 项目 | 基线最好 / 均值 DPS | 优化后最好 / 均值 DPS | Δ最好 | 基线命中率 | 优化命中率 |",
                  "| --- | ---: | ---: | ---: | ---: | ---: |"]
        for item, (_, label) in ITEMS.items():
            b, f, d = baseline[mode][item], final[mode][item], result["delta"][mode][item]
            lines.append(
                f"| {label} | {fmt(b['dps_best'])} / {fmt(b['dps_mean'])} | "
                f"{fmt(f['dps_best'])} / {fmt(f['dps_mean'])} | {d['dps_best']:+.2f} | "
                f"{fmt(b['acc_best'])}% | {fmt(f['acc_best'])}% |")
        lines.append(
            f"| **加权（20/20/25/35）** | **{fmt(baseline[mode]['weighted_best_dps'])}** / "
            f"{fmt(baseline[mode]['weighted_mean_dps'])} | "
            f"**{fmt(final[mode]['weighted_best_dps'])}** / "
            f"{fmt(final[mode]['weighted_mean_dps'])} | "
            f"{result['delta'][mode]['weighted_best_dps']:+.2f} | | |")
        lines.append("")
    args.out.with_suffix(".md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
