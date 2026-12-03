#!/usr/bin/env python3
"""far 报告数字提取器：读取 bench run 目录，输出 before/after 对照表用到的关键指标。

用法：python3 far_tables.py <label>=<run_dir> [<label>=<run_dir> ...]

只读取 run 目录内由 experiments/bench.py + experiments/analyze_run.py 产出的日志；
GT 仅用于离线评估（bias/误差统计），不进入在线控制。
"""
import json
import os
import sys


def load(run):
    path = os.path.join(run, "summary.json")
    if os.path.exists(path):
        return json.load(open(path))
    return {"attempts": [], "aggregate": {}}


def score_of(run, stem):
    path = os.path.join(run, stem + "_scores.json")
    return json.load(open(path)) if os.path.exists(path) else None


def fmt(v, nd=1):
    return ("%%.%df" % nd) % v if isinstance(v, (int, float)) else ""


def attempt_row(label, scene, summary_run, attempt):
    a = attempt
    s = a["score"]
    c = a.get("coverage", {})
    proc = c.get("processing_ms", {}) or {}
    age = c.get("age_ms", {}) or {}
    io = a.get("io", {})
    gt = a.get("gt_aim", {}) or {}
    b = a.get("ballistics", {}) or {}
    row = [
        label, scene, str(a["attempt"]),
        "%d/%d" % (s["hits"], s["shots"]),
        fmt(s.get("accuracy_percent")), fmt(s.get("dps")), str(s.get("off_target", "")),
        fmt(c.get("control_percent")), fmt(c.get("detections_mean"), 2),
        "%s/%s" % (fmt(proc.get("p50")), fmt(proc.get("p90"))),
        "%s/%s" % (fmt(age.get("p50")), fmt(age.get("p90"))),
        fmt(io.get("can_fire_percent")),
        "%s" % ("" if not gt else "%s/%s" % (fmt(gt.get("pitch_error", {}).get("median_deg"), 2),
                                             fmt(gt.get("pitch_error", {}).get("p90_abs_deg"), 2))),
        "%s" % ("" if not gt else "%.1f/%.1f/%.1f" % tuple(x * 100 for x in gt.get("bias_m", [0, 0, 0]))),
        "%s" % ("" if not b else ",".join("%s=%d" % (k, v) for k, v in b.get("kinds", {}).items())),
    ]
    return row


def main():
    header = ["run", "场景", "#", "hits/shots", "acc%", "DPS", "off", "control%", "det均值",
              "proc p50/p95", "age p50/p95", "can_fire%", "pitch err中位/p90°",
              "GT bias x/y/z cm", "弹着分类"]
    rows = []
    for spec in sys.argv[1:]:
        label, run = spec.split("=", 1)
        summ = load(run)
        for a in summ.get("attempts", []):
            rows.append(attempt_row(label, a["scene"], run, a))
        if not summ.get("attempts"):
            # fallback: scores only
            for stem in sorted(x[: -len("_scores.json")] for x in os.listdir(run)
                               if x.endswith("_scores.json")):
                js = score_of(run, stem)
                scene = stem.rsplit("_", 1)[0]
                slot = {"static": 0, "translation": 1, "rotation": 2}[scene]
                s = js["targets"][slot]
                rows.append([label, scene, stem.rsplit("_", 1)[1], "%d/%d" % (s["hits"], s["shots"]),
                             fmt(s.get("accuracy_percent")), fmt(s.get("dps")), str(s.get("off_target")),
                             "", "", "", "", "", "", "", ""])
    print("| " + " | ".join(header) + " |")
    print("|" + "|".join(["---"] * len(header)) + "|")
    for r in rows:
        print("| " + " | ".join(r) + " |")


if __name__ == "__main__":
    main()
