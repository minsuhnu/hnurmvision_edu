"""把 /tmp/det_lab_runs/matrix.json 转成 before/after Markdown 表（含相对 base 的 delta）。
用法: python3 experiments/det_lab/compare_table.py [matrix.json]
"""
import json
import sys
from pathlib import Path

path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("/tmp/det_lab_runs/matrix.json")
table = json.loads(path.read_text())
scenes = ["static_near", "static_far", "translation", "rotation"]
variants = list(table.keys())
metrics = [
    ("frame_coverage", "coverage%", 100.0),
    ("primary_recall", "primary%", 100.0),
    ("plate_recall", "plate%", 100.0),
    ("corner_p50", "corner_p50", 1.0),
    ("corner_p90", "corner_p90", 1.0),
    ("fp_rate", "fp%", 100.0),
    ("det_per_frame", "det/frame", 1.0),
]
print("| scene | variant | " + " | ".join(m[1] for m in metrics) + " |")
print("|" + "---|" * (2 + len(metrics)))
for scene in scenes:
    base = table.get("base", {}).get(scene)
    for variant in variants:
        m = table.get(variant, {}).get(scene)
        if not m:
            continue
        values = []
        for key, _, scale in metrics:
            if key in ("corner_p50", "corner_p90"):
                v = m["corner_error"].get(key.replace("corner_", ""))
            else:
                v = m.get(key)
            values.append(f"{v*scale:.2f}" if isinstance(v, (int, float)) else "-")
        print(f"| {scene} | {variant} | " + " | ".join(values) + " |")
print()
print("delta vs base（正=提升；corner/fp 负=提升）:")
for scene in scenes:
    base = table.get("base", {}).get(scene)
    if not base:
        continue
    for variant in variants:
        if variant == "base":
            continue
        m = table.get(variant, {}).get(scene)
        if not m:
            continue
        def val(x, key):
            if key in ("corner_p50", "corner_p90"):
                return x["corner_error"].get(key.replace("corner_", ""), 0.0)
            return x.get(key, 0.0)
        parts = []
        for key, label, scale in metrics:
            b = val(base, key)
            c = val(m, key)
            parts.append(f"{label}={(c-b)*scale:+.2f}")
        print(f"  {scene}/{variant}: " + " ".join(parts))
