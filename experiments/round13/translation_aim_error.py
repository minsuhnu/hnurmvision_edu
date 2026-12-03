"""Per-shot aim error for the translating target (GT geometry from vehicle.glb + training motion)."""
import json
import sys
import numpy as np

sys.path.insert(0, "/home/minsu/RM/hnurmvision_edu/experiments/round13")
from gt_armor import VehicleModel, target_pose, armor_world  # noqa: E402


def main(run, t0, t1, tx=-6.5):
    model = VehicleModel()
    launches = {}
    for line in open(run + "/hits.jsonl"):
        d = json.loads(line)
        if d["event"] == "launch":
            launches[d["shot_id"]] = d
    rows = []
    for sid, sh in launches.items():
        if not (t0 <= sh["t"] <= t1) or sh["selected"] != 1:
            continue
        o = np.array(sh["origin"]); v = np.array(sh["velocity"]); g = np.array(sh["gravity"])
        u = v / np.linalg.norm(v)
        cand = []
        for i in range(4):
            def sd(t):
                p = o + v * t + 0.5 * g * t * t
                root, yaw = target_pose(1, sh["t"] + t, targets_x=tx)
                pl = armor_world(model, root, yaw)[i]
                return np.dot(p - pl["center"], pl["normal"]), p, pl
            lo, hi = 0.0, 0.30
            s_lo, s_hi = sd(lo)[0], sd(hi)[0]
            if s_lo * s_hi > 0:
                continue
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                if sd(mid)[0] * s_lo > 0:
                    lo = mid
                else:
                    hi = mid
            t = 0.5 * (lo + hi)
            _, p, pl = sd(t)
            rel = p - pl["center"]
            w = float(np.dot(rel, pl["axis_w"])); h = float(np.dot(rel, pl["axis_h"]))
            facing = float(np.dot(pl["normal"], -u))
            cand.append((float(np.hypot(w / pl["half_w"], h / pl["half_h"])), w, h, facing))
        if not cand:
            continue
        cand.sort()
        rows.append(cand[0])
    a = np.array(rows)
    print("shots", len(a))
    for k, name in enumerate(["score", "w", "h", "facing"]):
        print(" ", name, "p5/25/50/75/95", np.round(np.percentile(a[:, k], [5, 25, 50, 75, 95]), 4))
    print("  frac inside plate:", round(float(np.mean(a[:, 0] < 1.0)), 3),
          " facing>0.01:", round(float(np.mean(a[:, 3] > 0.01)), 3))


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("run"); ap.add_argument("--t0", type=float, default=0.0)
    ap.add_argument("--t1", type=float, default=55.0); ap.add_argument("--tx", type=float, default=-6.5)
    a = ap.parse_args()
    main(a.run, a.t0, a.t1, a.tx)
