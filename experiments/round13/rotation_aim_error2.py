"""Per-shot aim error against the rotating target, using each plate's own plane crossing."""
import json
import sys
import numpy as np

sys.path.insert(0, "/home/minsu/RM/hnurmvision_edu/experiments/round13")
from gt_armor import VehicleModel, target_pose, armor_world  # noqa: E402


def main(run, t0, t1, tx):
    model = VehicleModel()
    launches = {}
    for line in open(run + "/hits.jsonl"):
        d = json.loads(line)
        if d["event"] == "launch":
            launches[d["shot_id"]] = d
    rows = []
    for sid, sh in launches.items():
        if not (t0 <= sh["t"] <= t1) or sh["selected"] != 2:
            continue
        o = np.array(sh["origin"]); v = np.array(sh["velocity"]); g = np.array(sh["gravity"])
        u = v / np.linalg.norm(v)
        cand = []
        for i in range(4):
            # find crossing of plate i's plane by bisection on signed distance
            def sd(t):
                p = o + v * t + 0.5 * g * t * t
                root, yaw = target_pose(2, sh["t"] + t, targets_x=tx)
                pl = armor_world(model, root, yaw)[i]
                return np.dot(p - pl["center"], pl["normal"]), p, pl
            lo, hi = 0.0, 0.30
            s_lo = sd(lo)[0]; s_hi = sd(hi)[0]
            if s_lo * s_hi > 0:
                continue
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                if sd(mid)[0] * s_lo > 0:
                    lo = mid
                else:
                    hi = mid
            t = 0.5 * (lo + hi)
            d, p, pl = sd(t)
            rel = p - pl["center"]
            w = float(np.dot(rel, pl["axis_w"])); h = float(np.dot(rel, pl["axis_h"]))
            facing = float(np.dot(pl["normal"], -u))
            score = float(np.hypot(w / pl["half_w"], h / pl["half_h"]))
            cand.append((score, i, w, h, facing, t, float(d)))
        if not cand:
            continue
        cand.sort()
        score, i, w, h, facing, t, d = cand[0]
        # second-best for ambiguity
        rows.append((w, h, facing, t, score, i, len(cand)))
    a = np.array([r[:5] for r in rows])
    print("n", len(a), "plates crossed", np.bincount([r[6] for r in rows]))
    for k, name in enumerate(["w", "h", "facing", "tof", "score"]):
        print(name, "p5/25/50/75/95", np.round(np.percentile(a[:, k], [5, 25, 50, 75, 95]), 4))
    print("frac facing>0.01:", round(float(np.mean(a[:, 2] > 0.01)), 3))
    print("frac |w|<0.0676:", round(float(np.mean(np.abs(a[:, 0]) < 0.0676)), 3))
    print("frac |h|<0.0627:", round(float(np.mean(np.abs(a[:, 1]) < 0.0627)), 3))
    print("frac fully inside plate:", round(float(np.mean((np.abs(a[:, 0]) < 0.0676) & (np.abs(a[:, 1]) < 0.0627))), 3))
    print("plate index of best", np.bincount([r[5] for r in rows], minlength=4))
    h1, e1 = np.histogram(a[:, 0], bins=np.linspace(-0.25, 0.25, 26))
    print("w hist:", {round(float(e), 2): int(c) for c, e in zip(h1, e1) if c})


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("run"); ap.add_argument("--t0", type=float, default=55)
    ap.add_argument("--t1", type=float, default=105); ap.add_argument("--tx", type=float, default=-6.5)
    a = ap.parse_args()
    main(a.run, a.t0, a.t1, a.tx)
