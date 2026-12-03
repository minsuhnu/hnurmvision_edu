"""QueryFailure 归因：与弹着几何、朝向、子帧相位是否相关。

对每一发（round13 数据）用 vehicle.glb 真值重建板面，算出弹道与正对板的交点
（w/h 偏移、facing、弹道与板面法线夹角、发射时刻在 120 Hz 物理帧内的相位），
再按仿真器记录的 impact kind（Armor / QueryFailure）分组比较。
若两组分布一致 → QF 与瞄准无关（环境上限）；若某量显著可分 → 可以针对性优化。
"""
import json
import sys

import numpy as np

sys.path.insert(0, "/home/minsu/RM/hnurmvision_edu/experiments/round13")
from gt_armor import VehicleModel, target_pose, armor_world  # noqa: E402


def analyze(run, t0, t1, tx=-6.5, kind=2):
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
        if not (t0 <= sh["t"] <= t1) or sh["selected"] != kind:
            continue
        rec = impacts.get(sid)
        if rec is None:
            continue
        o = np.array(sh["origin"]); v = np.array(sh["velocity"]); g = np.array(sh["gravity"])
        u = v / np.linalg.norm(v)
        best = None
        t = 0.0
        while t < 0.30:
            p = o + v * t + 0.5 * g * t * t
            root, yaw = target_pose(kind, sh["t"] + t, targets_x=tx)
            plates = armor_world(model, root, yaw)
            for i, pl in enumerate(plates):
                d = abs(np.dot(p - pl["center"], pl["normal"]))
                rel = p - pl["center"]
                w = float(np.dot(rel, pl["axis_w"])); h = float(np.dot(rel, pl["axis_h"]))
                facing = float(np.dot(pl["normal"], -u))
                score = float(np.hypot(w / pl["half_w"], h / pl["half_h"]))
                if facing > 0.01 and (best is None or score < best[0]):
                    best = (score, w, h, facing, t)
            if best is not None and best[0] < 0.95:
                break
            t += 2e-4
        if best is None:
            continue
        score, w, h, facing, tof = best
        # 物理帧相位：仿真 fixed_hz = 120，发射时刻在帧内的相位
        phase = (sh["t"] * 120.0) % 1.0
        rows.append((score, abs(w), abs(h), facing, tof, phase, rec["kind"]))
    a = np.array([r[:6] for r in rows], dtype=float)
    kinds = [r[6] for r in rows]
    idx_a = [i for i, k in enumerate(kinds) if k == "Armor"]
    idx_q = [i for i, k in enumerate(kinds) if k == "QueryFailure"]
    print("shots with front plate crossing:", len(rows), "Armor", len(idx_a), "QF", len(idx_q))
    names = ["score", "|w|", "|h|", "facing", "tof", "tick_phase"]
    for k in range(6):
        pa = np.percentile(a[idx_a, k], [10, 50, 90]) if idx_a else [0, 0, 0]
        pq = np.percentile(a[idx_q, k], [10, 50, 90]) if idx_q else [0, 0, 0]
        print("%-10s armor %s  QF %s" % (names[k], np.round(pa, 3), np.round(pq, 3)))
    if idx_a and idx_q:
        from statistics import mean
        for k in range(6):
            print("  mean %-10s armor %.4f  QF %.4f" % (names[k], a[idx_a, k].mean(), a[idx_q, k].mean()))
        # 分箱看 QF 比例
        for k, name in ((0, "score"), (3, "facing"), (5, "tick_phase")):
            edges = np.linspace(a[:, k].min(), a[:, k].max() + 1e-9, 6)
            print("  %s 分箱 QF 比例:" % name, end=" ")
            for lo, hi in zip(edges[:-1], edges[1:]):
                sel = np.where((a[:, k] >= lo) & (a[:, k] < hi))[0]
                if len(sel) < 5:
                    continue
                qf = np.mean([kinds[i] == "QueryFailure" for i in sel])
                print("[%.2f,%.2f):%d%%(n=%d)" % (lo, hi, round(100 * qf), len(sel)), end=" ")
            print()


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("run"); ap.add_argument("--t0", type=float, default=0)
    ap.add_argument("--t1", type=float, default=200); ap.add_argument("--tx", type=float, default=-6.5)
    ap.add_argument("--kind", type=int, default=2)
    a = ap.parse_args()
    analyze(a.run, a.t0, a.t1, a.tx, a.kind)
