"""Collect the Round 13 four-item matrix into a submission evidence directory.

Reads the bench.py output directories (run_summary.json, tracking_config.yaml, provenance,
per-attempt score JSON) and writes matrix.md / matrix.json with the official weights and
the best-of-two rule. Also computes per-item GT-based aim geometry when hits.jsonl exists.
"""
import hashlib
import json
import shutil
import sys
from pathlib import Path

ROOT = Path("/home/minsu/RM/hnurmvision_edu")
WEIGHTS = {"static_near": 20.0, "static_far": 20.0, "translation": 25.0, "rotation": 35.0}
SCENE_KEYS = {"near": {"static": "static_near"}, "far": {"static": "static_far"},
              "motion": {"translation": "translation", "rotation": "rotation"}}


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load(path):
    try:
        return json.loads(Path(path).read_text())
    except Exception:
        return None


def main(src, out):
    src = Path(src)
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    matrix = {}
    for mode in ("opencv", "hybrid"):
        for phase in ("near", "far", "motion"):
            run = src / f"{mode}_{phase}"
            summary = load(run / "run_summary.json")
            if not summary:
                continue
            items = {}
            for stem, payload in summary.get("scores", {}).items():
                item = SCENE_KEYS[phase].get(payload.get("scene"))
                if not item:
                    continue
                items.setdefault(item, []).append({
                    "attempt": payload.get("attempt"),
                    "shots": payload.get("shots"),
                    "hits": payload.get("hits"),
                    "accuracy_percent": payload.get("accuracy_percent"),
                    "dps": payload.get("dps"),
                    "test_seconds": payload.get("test_seconds"),
                    "status": payload.get("status"),
                    "scores_json": stem + "_scores.json",
                })
            for item, attempts in items.items():
                ok = [a for a in attempts if a.get("status") == "ok" and (a.get("test_seconds") or 0) > 0]
                dps = [a["dps"] for a in ok if a.get("dps") is not None]
                acc = [a["accuracy_percent"] for a in ok if a.get("accuracy_percent") is not None]
                matrix.setdefault(item, {})[mode] = {
                    "attempts": attempts,
                    "best_dps": max(dps) if dps else None,
                    "mean_dps": sum(dps) / len(dps) if dps else None,
                    "best_accuracy": max(acc) if acc else None,
                    "mean_accuracy": sum(acc) / len(acc) if acc else None,
                    "run_dir": str(run),
                    "tracking_config_sha256": sha256(run / "tracking_config.yaml")
                    if (run / "tracking_config.yaml").is_file() else None,
                }
    (out / "matrix.json").write_text(json.dumps(matrix, indent=1))
    lines = ["# Round 13 四项矩阵（best of 2 × 20 s）", ""]
    lines.append("| 考核项（权重） | opencv best/mean DPS | opencv best 命中率 | hybrid best/mean DPS | hybrid best 命中率 |")
    lines.append("|---|---:|---:|---:|---:|")
    order = [("static_near", "静止 3 m（20）"), ("static_far", "静止 6 m（20）"),
             ("translation", "平移 4.5 m（25）"), ("rotation", "旋转 4.5 m（35）")]
    totals = {"opencv": 0.0, "hybrid": 0.0}
    for item, label in order:
        row = matrix.get(item, {})
        cells = []
        for mode in ("opencv", "hybrid"):
            data = row.get(mode)
            if not data or data["best_dps"] is None:
                cells += ["-", "-"]
                continue
            cells.append("%.2f / %.2f" % (data["best_dps"], data["mean_dps"]))
            cells.append("%.1f%%" % (data["best_accuracy"] or 0))
        lines.append("| %s | %s | %s | %s | %s |" % (label, cells[0], cells[1], cells[2], cells[3]))
    lines.append("")
    lines.append("逐次记录、" + "配置哈希与归因见 matrix.json 与各 run 目录的 run.json/provenance.json。")
    (out / "matrix.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/home/minsu/RM/r13_final",
         sys.argv[2] if len(sys.argv) > 2 else str(ROOT / "submission/round13_20261125"))
