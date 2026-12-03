"""Estimate how much of the rotating-target aim error is missing lead.

For every recorded shot at the rotating target, rebuild the true plate pose at launch and
at impact from vehicle.glb plus the training motion, then express the aim ray's crossing
point in the plate's width axis.  Regressing that error on the lead the plate actually
needed separates "prediction noise" from "systematic under/over-lead".
"""
import json
import sys

import numpy as np

sys.path.insert(0, "/home/minsu/RM/hnurmvision_edu/experiments/round13")
from gt_armor import VehicleModel, target_pose, armor_world  # noqa: E402


def main(run, t0, t1, targets_x=-6.5, omega=2.0):
    model = VehicleModel()
    launches, impacts = {}, {}
    for line in open(run + "/hits.jsonl"):
        d = json.loads(line)
        if d["event"] == "launch":
            launches[d["shot_id"]] = d
        elif d["event"] == "impact":
            impacts[d["shot_id"]] = d
    rows = []
    for sid, sh in launches.items():
        if not (t0 <= sh["t"] <= t1) or sh["selected"] != 2:
            continue
        o = np.array(sh["origin"]); v = np.array(sh["velocity"]); g = np.array(sh["gravity"])
        tl = sh["t"]
        # find the plate the aim ray hits (front-facing), else skip
        t = 0.0
        hit = None
        while t < 0.4:
            p = o + v * t + 0.5 * g * t * t
            root, yaw = target_pose(2, tl + t, targets_x=targets_x, omega=omega)
            plates = armor_world(model, root, yaw)
            for i, pl in enumerate(plates):
                d = np.dot(p - pl["center"], pl["normal"])
                if abs(d) < 0.0085:
                    rel = p - pl["center"]
                    w = np.dot(rel, pl["axis_w"]); h = np.dot(rel, pl["axis_h"])
                    if abs(w) <= pl["half_w"] + 0.0085 and abs(h) <= pl["half_h"] + 0.0085:
                        facing = np.dot(pl["normal"], -v / np.linalg.norm(v))
                        if facing > 0.01:
                            hit = (i, w, h, t, facing)
                            break
            if hit:
                break
            t += 1e-4
        if not hit:
            continue
        i, w, h, t_imp, facing = hit
        # plate pose at launch (to measure the required lead in the width axis at impact)
        root1, yaw1 = target_pose(2, tl + t_imp, targets_x=targets_x, omega=omega)
        pl1 = armor_world(model, root1, yaw1)[i]
        root0, yaw0 = target_pose(2, tl, targets_x=targets_x, omega=omega)
        pl0 = armor_world(model, root0, yaw0)[i]
        lead = np.dot(pl1["center"] - pl0["center"], pl1["axis_w"])
        # lateral velocity at impact projected on width axis
        vel = np.cross(np.array([0.0, omega, 0.0]), pl1["center"] - root1)
        vw = np.dot(vel, pl1["axis_w"])
        rows.append((w, h, lead, vw, facing, t_imp, sid))
    a = np.array([r[:6] for r in rows])
    print("n", len(a))
    print("w p10/50/90", np.round(np.percentile(a[:, 0], [10, 50, 90]), 4))
    print("lead p10/50/90", np.round(np.percentile(a[:, 2], [10, 50, 90]), 4))
    # regression w = a*lead + b
    A = np.stack([a[:, 2], np.ones(len(a))], 1)
    coef, *_ = np.linalg.lstsq(A, a[:, 0], rcond=None)
    print("w = %.3f*lead + %.4f (slope 0 = perfect lead, -1 = zero lead)" % (coef[0], coef[1]))
    r = np.corrcoef(a[:, 0], a[:, 2])[0, 1]
    print("corr(w, lead) = %.3f" % r)
    print("residual std after fit %.4f, raw std %.4f" % (
        np.std(a[:, 0] - A @ coef), np.std(a[:, 0])))


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("run"); ap.add_argument("--t0", type=float, default=55)
    ap.add_argument("--t1", type=float, default=105); ap.add_argument("--tx", type=float, default=-6.5)
    args = ap.parse_args()
    main(args.run, args.t0, args.t1, args.tx)
