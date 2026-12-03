"""Rebuild every recorded projectile's true geometry against the training targets.

For each launch/impact pair in a Daedalus FlightTrace (hits.jsonl) this reconstructs the
four armour plates from vehicle.glb + src/training.rs motion and evaluates where the
bullet actually crossed each plate, so misses can be attributed to aim error, back-face
(facing) rejection, chassis occlusion or a simulator query failure.
"""
import argparse
import collections
import json
import sys

import numpy as np

sys.path.insert(0, "/home/minsu/RM/hnurmvision_edu/experiments/round13")
from gt_armor import VehicleModel, target_pose, armor_world  # noqa: E402


def load_trace(path):
    launches = {}
    impacts = []
    for line in open(path):
        d = json.loads(line)
        if d["event"] == "launch":
            launches[d["shot_id"]] = d
        elif d["event"] == "impact":
            impacts.append(d)
    return launches, impacts


def bullet_pos(origin, vel, gravity, dt):
    return origin + vel * dt + 0.5 * gravity * dt * dt


def first_plate_hit(model, plate_list, origin, vel, gravity, radius, t0, horizon=0.6,
                    step=2e-4):
    """Walk the bullet and return the first armour contact (plane crossing inside the
    rectangle expanded by radius), plus per-plate closest-approach diagnostics."""
    best = None
    closest = {i: (1e9, None, None) for i in range(4)}
    t = 0.0
    while t <= horizon:
        p = bullet_pos(origin, vel, gravity, t)
        for i, pl in enumerate(plate_list):
            d = np.dot(p - pl["center"], pl["normal"])
            if abs(d) < closest[i][0]:
                rel = p - pl["center"]
                closest[i] = (abs(d), np.dot(rel, pl["axis_w"]), np.dot(rel, pl["axis_h"]))
        if best is None:
            for i, pl in enumerate(plate_list):
                d = np.dot(p - pl["center"], pl["normal"])
                if abs(d) >= radius:
                    continue
                rel = p - pl["center"]
                w = np.dot(rel, pl["axis_w"])
                h = np.dot(rel, pl["axis_h"])
                if abs(w) <= pl["half_w"] + radius and abs(h) <= pl["half_h"] + radius:
                    best = (i, t, np.array([w, h]))
                    break
        if best is not None:
            break
        t += step
    return best, closest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--kind", type=int, default=2)
    ap.add_argument("--targets-x", type=float, default=-6.5)
    ap.add_argument("--amplitude", type=float, default=0.5)
    ap.add_argument("--period", type=float, default=np.pi)
    ap.add_argument("--omega", type=float, default=2.0)
    ap.add_argument("--t0", type=float, default=0.0, help="first launch time of the window")
    ap.add_argument("--t1", type=float, default=1e9)
    ap.add_argument("--dump", default="")
    args = ap.parse_args()

    model = VehicleModel()
    launches, impacts = load_trace(f"{args.run}/hits.jsonl")
    impacts_by_shot = {d["shot_id"]: d for d in impacts}
    rows = []
    for sid, sh in sorted(launches.items()):
        if not (args.t0 <= sh["t"] <= args.t1):
            continue
        origin = np.array(sh["origin"])
        vel = np.array(sh["velocity"])
        gravity = np.array(sh["gravity"])
        radius = sh.get("radius", 0.0085)
        best = None
        best_t = None
        # coarse search over the whole flight with target motion
        step = 2e-4
        t = 0.0
        closest = {i: (1e9, 0.0, 0.0, 0.0) for i in range(4)}
        while t < 0.6:
            p = bullet_pos(origin, vel, gravity, t)
            root_pos, yaw = target_pose(args.kind, sh["t"] + t, targets_x=args.targets_x,
                                        amplitude=args.amplitude, period=args.period,
                                        omega=args.omega)
            plates = armor_world(model, root_pos, yaw)
            for i, pl in enumerate(plates):
                d = np.dot(p - pl["center"], pl["normal"])
                rel = p - pl["center"]
                w = np.dot(rel, pl["axis_w"])
                h = np.dot(rel, pl["axis_h"])
                if abs(d) < closest[i][0]:
                    closest[i] = (abs(d), w, h, t)
                if best is None and abs(d) < radius and abs(w) <= pl["half_w"] + radius \
                        and abs(h) <= pl["half_h"] + radius:
                    # outward facing dot for the incoming bullet
                    facing = np.dot(pl["normal"], -vel / np.linalg.norm(vel))
                    best = (i, w, h, facing)
                    best_t = t
            if best is not None:
                break
            t += step
        rec = impacts_by_shot.get(sid)
        kind = rec["kind"] if rec else "None"
        rows.append({
            "shot": sid, "t_launch": sh["t"], "geom_plate": None if best is None else best[0],
            "geom_w": None if best is None else best[1], "geom_h": None if best is None else best[2],
            "geom_facing": None if best is None else best[3], "tof": best_t,
            "impact_kind": kind,
        })
    # summary
    c = collections.Counter()
    for r in rows:
        if r["geom_plate"] is None:
            c["geom_miss"] += 1
        elif r["geom_facing"] is not None and r["geom_facing"] > 0.01:
            c["geom_front"] += 1
        else:
            c["geom_back"] += 1
    print("shots", len(rows), dict(c))
    print("impact kinds", collections.Counter(r["impact_kind"] for r in rows))
    # cross tab geom vs recorded
    print("cross")
    for g in ("geom_front", "geom_back", "geom_miss"):
        pass
    # facing distribution
    fac = [r["geom_facing"] for r in rows if r["geom_facing"] is not None]
    if fac:
        print("facing p10/p50/p90", np.round(np.percentile(fac, [10, 50, 90]), 3))
    # lateral/vertical offsets for geometric front hits
    for key in ("geom_w", "geom_h"):
        v = [r[key] for r in rows if r[key] is not None]
        if v:
            print(key, "p10/p50/p90", np.round(np.percentile(v, [10, 50, 90]), 4))
    if args.dump:
        json.dump(rows, open(args.dump, "w"), indent=1)


if __name__ == "__main__":
    main()
