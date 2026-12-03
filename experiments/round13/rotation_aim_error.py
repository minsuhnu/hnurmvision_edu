"""Aim-error decomposition for every shot fired at the rotating target.

For each launch, find the plate the shot was aimed at (minimum normalised offset at the
plane crossing) and report the lateral/vertical miss, the plate phase and facing.
"""
import json
import sys
import numpy as np

sys.path.insert(0, "/home/minsu/RM/hnurmvision_edu/experiments/round13")
from gt_armor import VehicleModel, target_pose, armor_world  # noqa: E402

R = 0.0085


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
        best = None
        t = 0.0
        while t < 0.35:
            p = o + v * t + 0.5 * g * t * t
            root, yaw = target_pose(2, sh["t"] + t, targets_x=tx)
            plates = armor_world(model, root, yaw)
            for i, pl in enumerate(plates):
                d = abs(np.dot(p - pl["center"], pl["normal"]))
                rel = p - pl["center"]
                w = float(np.dot(rel, pl["axis_w"])); h = float(np.dot(rel, pl["axis_h"]))
                score = max(abs(w) / pl["half_w"], abs(h) / pl["half_h"])
                if best is None or score < best[0]:
                    facing = np.dot(pl["normal"], -v / np.linalg.norm(v))
                    best = (score, i, w, h, facing, t, np.dot(rel, pl["normal"]))
            if best is not None and best[0] < 0.9:
                break
            t += 2e-4
        if best is None:
            continue
        score, i, w, h, facing, t_imp, dnorm = best
        rows.append((w, h, facing, dnorm, t_imp))
    a = np.array(rows)
    print("n", len(a))
    for k, name in enumerate(["w", "h", "facing", "dnorm", "tof"]):
        print(name, "p5/25/50/75/95", np.round(np.percentile(a[:, k], [5, 25, 50, 75, 95]), 4))
    print("frac |w|>0.0676:", round(float(np.mean(np.abs(a[:, 0]) > 0.0676)), 3))
    print("frac h>0.0627:", round(float(np.mean(a[:, 1] > 0.0627)), 3), "h<-0.0627:", round(float(np.mean(a[:, 1] < -0.0627)), 3))
    print("frac |dnorm|<0.0085:", round(float(np.mean(np.abs(a[:, 3]) < 0.0085)), 3))
    # histogram of w
    hist, edges = np.histogram(a[:, 0], bins=np.linspace(-0.2, 0.2, 21))
    for c, e in zip(hist, edges):
        print("  w %+.3f..: %d" % (e, c))


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("run"); ap.add_argument("--t0", type=float, default=55)
    ap.add_argument("--t1", type=float, default=105); ap.add_argument("--tx", type=float, default=-6.5)
    a = ap.parse_args()
    main(a.run, a.t0, a.t1, a.tx)
