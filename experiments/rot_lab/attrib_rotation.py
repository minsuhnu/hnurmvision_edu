"""Attribution of rotating-target losses for one bench run (baseline rotation session).

Reads a bench run directory (aim.jsonl / hits.jsonl / gt.jsonl / run.json / config.toml)
plus the real C++ RotationEstimator replay of the exact same observation stream
(experiments/rot_lab/replay_rotation_env.cpp, validated to reproduce every recorded
estimator frame bit-for-bit) and answers, for section 1 of docs/rot_lab_report.md:

  1. control-interruption gaps: duration histogram and time-weighted attribution by the
     tracking diagnostic that caused them, converted to DPS;
  2. rotation-model coverage: rotation_used / estimator-valid fractions and the invalid
     reason breakdown (recorded online + replay);
  3. per-shot hit/miss attribution: impact kind (Armor/Body/Environment), impact point
     vs reconstructed GT plate centre in the plate's own width/height axes, converted to
     yaw/pitch angular miss, joined with the aim frame that issued the command
     (rotation_used / diagnostic at decision time);
  4. prediction error vs the required prediction horizon (image age + aim lead + flight),
     using the replay estimator's four-slot prediction at the impact time and GT.

GT plate poses are reconstructed with experiments/round13/gt_armor.py (same convention as
rotation_aim_error2.py: everything in simulator/BeVY world coordinates, where hits.jsonl
launch/impact points live).  All analysis is read-only with respect to the run directory.

Usage:
  python3 experiments/rot_lab/attrib_rotation.py /tmp/rm-base-matrix/opencv_rotation \
      --out /tmp/rot_lab/attrib_rotation.json [--replay-csv /tmp/rot_lab/rot_est.csv]

The replay CSV is produced by:
  g++ -O2 -std=c++17 -I include -I /usr/include/eigen3 \
      experiments/rot_lab/replay_rotation_env.cpp src/rotation_model.cpp \
      -o /tmp/rot_lab_bin/replay_en
  python3 experiments/rot_lab/extract_observations.py RUN --out /tmp/rot_lab/rot
  /tmp/rot_lab_bin/replay_en /tmp/rot_lab/rot_obs.txt \
      --params /tmp/rot_lab/rot_params.txt --out /tmp/rot_lab/rot_est.csv
"""
import argparse
import json
import math
import re
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

ROUND13 = Path("/home/minsu/RM/hnurmvision_edu/experiments/round13")
sys.path.insert(0, str(ROUND13))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from gt_armor import VehicleModel, armor_world, target_pose  # noqa: E402

import extract_observations as extract  # noqa: E402

SCENE_SLOT = {"static": 0, "translation": 1, "rotation": 2}
FAIL_DIAGNOSTICS = {
    "no associated detection": "no_associated_detection",
    "observation beyond max target range": "beyond_max_range",
    "mesh observable refinement rejected": "mesh_refinement_rejected",
    "no feasible PnP candidate": "no_feasible_pnp",
    "no declared observation model": "no_observation_model",
    "invalid CENTER conversion": "invalid_center",
}


def bevy_to_map(vector):
    m = np.asarray(vector, dtype=float)
    return np.array([-m[2], -m[0], m[1]])


def map_to_bevy(vector):
    m = np.asarray(vector, dtype=float)
    return np.array([-m[1], m[2], -m[0]])


def jsonl(path):
    with open(path) as fh:
        for line in fh:
            try:
                yield json.loads(line)
            except json.JSONDecodeError:
                continue


def parse_toml_scalars(path):
    data, section = {}, ""
    try:
        text = Path(path).read_text()
    except OSError:
        return data
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        if line.startswith("[") and line.endswith("]"):
            section = line[1:-1].strip()
            continue
        if "=" not in line:
            continue
        key, value = line.split("=", 1)
        key, value = key.strip(), value.strip()
        try:
            if value.lower() in ("true", "false"):
                parsed = value.lower() == "true"
            elif value.startswith("["):
                parsed = json.loads(value)
            elif re.fullmatch(r"[-+]?[0-9]*\.?[0-9]+([eE][-+]?[0-9]+)?", value):
                parsed = float(value)
            else:
                parsed = value.strip('"')
        except (ValueError, json.JSONDecodeError):
            parsed = value
        data[section + "." + key if section else key] = parsed
    return data


def load_gt(run):
    rows = []
    for row in jsonl(run / "gt.jsonl"):
        tf = row.get("tf") or {}
        if "odom" not in tf:
            continue
        armors = {name: np.asarray(value[:3], dtype=float)
                  for name, value in tf.items() if name.startswith("armor_")}
        quats = {name: np.asarray(value[3:7], dtype=float)
                 for name, value in tf.items() if name.startswith("armor_") and len(value) >= 7}
        rows.append({"recv": row.get("recv", 0.0), "stamp": row.get("stamp"),
                     "odom": np.asarray(tf["odom"][:3], dtype=float),
                     "armors": armors, "quats": quats})
    rows.sort(key=lambda item: item["recv"])
    recv = np.asarray([row["recv"] for row in rows]) if rows else np.empty(0)
    stamped = [row for row in rows if row.get("stamp")]
    if len(stamped) > 10:
        fit = tuple(float(x) for x in np.polyfit([row["recv"] for row in stamped],
                                                 [row["stamp"] for row in stamped], 1))
    else:
        fit = (1.0, 0.0)
    return {"rows": rows, "recv": recv, "clock_fit": fit}


def gt_nearest(gt, monotonic, max_step=10):
    rows = gt["rows"]
    if not rows:
        return None
    index = int(np.searchsorted(gt["recv"], monotonic))
    index = min(max(index, 0), len(rows) - 1)
    if index > 0 and abs(gt["recv"][index - 1] - monotonic) < abs(gt["recv"][index] - monotonic):
        index -= 1
    best, best_dt = index, abs(gt["recv"][index] - monotonic)
    for step in range(1, max_step + 1):
        for candidate in (index - step, index + step):
            if 0 <= candidate < len(rows):
                delta = abs(gt["recv"][candidate] - monotonic)
                if delta < best_dt:
                    best, best_dt = candidate, delta
    return rows[best]


def windows(run, run_json):
    out = {}
    for action in run_json.get("actions") or []:
        purpose = action.get("purpose", "")
        if "(" not in purpose:
            continue
        stem = purpose.split("(")[1].rstrip(")")
        kind = purpose.split(" ")[0]
        if kind in ("start", "stop", "clear"):
            out.setdefault(stem, {})[kind] = action["t"]
    result = {}
    for stem, window in out.items():
        if "start" in window and "stop" in window:
            result[stem] = {"scene": stem.split("_")[0], "start": window["start"] + 0.05,
                            "stop": window["stop"] - 0.05,
                            "clear": window.get("clear")}
    return result


def estimate_timebase(gt, run, attempts):
    """monotonic clock value of simulator fixed_time t=0, then refined by Armor impacts."""
    launches, impacts, last_diag = [], [], None
    for row in jsonl(run / "hits.jsonl"):
        event = row.get("event")
        if event == "launch":
            launches.append(row)
        elif event == "impact":
            impacts.append(row)
        elif event == "diagnostics":
            last_diag = row
    if gt["clock_fit"] is None or last_diag is None or not gt["rows"]:
        return None, launches, impacts
    slope, intercept = gt["clock_fit"]
    epoch_offset = gt["rows"][-1]["stamp"] - last_diag["t"]
    mono0 = (epoch_offset - intercept) / slope
    all_windows = [(entry["start"], entry["stop"]) for entry in attempts]
    moving = [(entry["start"], entry["stop"]) for entry in attempts
              if entry["scene"] in ("translation", "rotation")]
    armor_impacts = [impact for impact in impacts
                     if impact.get("kind") == "Armor" and not impact.get("shadow")
                     and any(start - 0.5 <= impact["t"] + mono0 <= stop + 0.5
                             for start, stop in all_windows)]
    moving_impacts = [impact for impact in armor_impacts
                      if any(start - 0.5 <= impact["t"] + mono0 <= stop + 0.5
                             for start, stop in moving)]
    car_map = None
    best = None
    if moving_impacts:
        for delta in np.arange(-0.6, 0.6001, 0.002):
            total, count = 0.0, 0
            for impact in moving_impacts:
                truth = gt_nearest(gt, impact["t"] + mono0 + float(delta))
                if truth is None:
                    continue
                point = bevy_to_map(impact["point"])
                candidates = [point - position for position in truth["armors"].values()]
                if candidates:
                    total += min(float(np.linalg.norm(vector)) for vector in candidates)
                    count += 1
            if count and (best is None or total / count < best[1]):
                best = (float(delta), total / count, count)
        if best is not None and abs(best[0]) >= 0.598:
            best = None
    if best is not None:
        return {"mono_at_sim_zero": float(mono0 + best[0]), "source": "armor_impact_minimisation",
                "refine_delta_s": round(best[0], 4),
                "refine_mean_dist_cm": round(100.0 * best[1], 2),
                "refine_samples": best[2]}, launches, impacts
    return {"mono_at_sim_zero": float(mono0), "source": "unrefined"}, launches, impacts


def load_frames(run):
    frames = []
    for index, row in enumerate(jsonl(run / "aim.jsonl")):
        valid, omega, lateral_residual, slots, samples, reason = \
            extract.parse_rotation_value(row.get("rotation", ""))
        capture_t = row.get("capture_t", row.get("t", 0.0))
        frames.append({
            "i": index, "t": row.get("t", 0.0), "capture_t": capture_t,
            "processing_ms": row.get("processing_ms", 0.0), "age_ms": row.get("age_ms", 0.0),
            "phase": row.get("phase", ""), "observed": int(row.get("observed") or 0),
            "velocity_valid": int(row.get("velocity_valid") or 0),
            "control": int(row.get("control") or 0), "shoot": int(row.get("shoot_request") or 0),
            "rotation_used": int(row.get("rotation_used") or 0),
            "est_valid": int(valid), "omega": omega, "lateral_residual": lateral_residual,
            "slots": slots, "samples": samples, "reason": reason,
            "diagnostic": row.get("diagnostic", ""), "yaw": row.get("yaw", 0.0),
            "pitch": row.get("pitch", 0.0), "detections": int(row.get("detections") or 0),
            "roi_recovery": int(row.get("roi_recovery") or 0),
            "reacquired": int(row.get("reacquired") or 0),
            "impact_facing": float(row.get("impact_facing", 1.0)),
            "target_distance": float(row.get("target_distance", 0.0)),
            "frame": int(row.get("frame") or 0),
        })
    return frames


def reason_bucket(frame):
    diagnostic = frame["diagnostic"]
    for marker, bucket in FAIL_DIAGNOSTICS.items():
        if marker in diagnostic:
            return bucket
    if diagnostic.startswith("coast"):
        return "coast"
    if "reacquire:" in diagnostic:
        return "reacquire"
    if "PnP + statistical mesh observable fit" in diagnostic or \
            "approximate lightbar model" in diagnostic or \
            "mesh refinement rejected; approximate pose fallback" in diagnostic:
        return "observation_ok"
    return diagnostic or "unknown"


def frame_runs(frames):
    """Yield (start_index, stop_index, duration_s) for contiguous control==0 runs."""
    runs = []
    index = 0
    while index < len(frames):
        if frames[index]["control"] != 0:
            index += 1
            continue
        start = index
        while index < len(frames) and frames[index]["control"] == 0:
            index += 1
        stop = index  # exclusive
        if stop < len(frames):
            duration = frames[stop]["capture_t"] - frames[start]["capture_t"]
        else:
            duration = frames[-1]["capture_t"] - frames[start]["capture_t"]
        runs.append((start, stop, max(duration, 0.0)))
    return runs


def window_slice(frames, start, stop):
    return [frame for frame in frames if start <= frame["capture_t"] <= stop]


def control_gap_report(frames, window_start=None, window_stop=None):
    selected = frames if window_start is None else \
        [frame for frame in frames if window_start <= frame["capture_t"] <= window_stop]
    if not selected:
        return {}
    # per-frame dt weight = time until the next processed frame (clipped 0..80 ms)
    weights = []
    for i, frame in enumerate(selected):
        if i + 1 < len(selected):
            dt = selected[i + 1]["capture_t"] - frame["capture_t"]
        else:
            dt = np.median([selected[j + 1]["capture_t"] - selected[j]["capture_t"]
                            for j in range(len(selected) - 1)]) if len(selected) > 1 else 0.02
        weights.append(min(max(dt, 0.0), 0.08))
    total_time = sum(weights)
    control_time = sum(weight for weight, frame in zip(weights, selected) if frame["control"])
    bins = [0.0, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 1e9]
    run_list = []
    index = 0
    while index < len(selected):
        if selected[index]["control"] != 0:
            index += 1
            continue
        start = index
        while index < len(selected) and selected[index]["control"] == 0:
            index += 1
        stop = index
        duration = sum(weights[start:stop])
        first = selected[start]
        run_list.append({"start_t": first["capture_t"], "frames": stop - start,
                         "duration_s": duration, "bucket": sum(1 for b in bins[1:-1] if duration >= b),
                         "cause": reason_bucket(first), "phase": first["phase"],
                         "observed": first["observed"],
                         "velocity_valid": first["velocity_valid"],
                         "est_valid": first["est_valid"], "est_reason": first["reason"],
                         "diagnostic": first["diagnostic"]})
    frame_attribution, cause_attribution = defaultdict(float), defaultdict(float)
    for weight, frame in zip(weights, selected):
        if frame["control"] == 0:
            frame_attribution[reason_bucket(frame)] += weight
    for run in run_list:
        cause_attribution[(run["cause"], run["phase"], run["observed"])] += run["duration_s"]
    histogram = Counter()
    histogram_time = Counter()
    for run in run_list:
        key = ["0-20ms", "20-50ms", "50-100ms", "100-200ms", "200-500ms", "500ms-1s", ">1s"][run["bucket"]]
        histogram[key] += 1
        histogram_time[key] += run["duration_s"]
    return {
        "frames": len(selected), "total_time_s": total_time, "control_time_s": control_time,
        "control_duty": control_time / total_time if total_time else 0.0,
        "gap_runs": len(run_list), "gap_time_s": total_time - control_time,
        "gap_histogram": dict(histogram), "gap_histogram_time_s": dict(histogram_time),
        "frame_attribution_s": dict(frame_attribution),
        "cause_attribution_s": {"%s|%s|observed=%d" % key: value
                               for key, value in cause_attribution.items()},
        "top_gaps": sorted(run_list, key=lambda run: -run["duration_s"])[:12],
        "runs": run_list,
        "weights": weights,
    }


def rotation_coverage_report(frames, window_start=None, window_stop=None):
    selected = frames if window_start is None else \
        [frame for frame in frames if window_start <= frame["capture_t"] <= window_stop]
    count = len(selected)
    if not count:
        return {}
    used = sum(frame["rotation_used"] for frame in selected)
    est_valid = sum(frame["est_valid"] for frame in selected)
    invalid_reason = Counter(frame["reason"] for frame in selected if not frame["est_valid"])
    used_false = [frame for frame in selected if not frame["rotation_used"]]
    blocked = Counter()
    for frame in used_false:
        if frame["est_valid"]:
            if not frame["observed"]:
                blocked["est_valid_but_no_observation(coast/temp_lost)"] += 1
            elif not frame["velocity_valid"]:
                blocked["est_valid_but_velocity_invalid"] += 1
            else:
                blocked["est_valid_but_no_command"] += 1
        else:
            blocked["est_invalid"] += 1
    released = Counter()
    for frame in selected:
        if frame["rotation_used"] and not frame["est_valid"]:
            released["latched_last_valid"] += 1
    return {
        "frames": count,
        "rotation_used": used, "rotation_used_percent": 100.0 * used / count,
        "est_valid_percent": 100.0 * est_valid / count,
        "observed_percent": 100.0 * sum(frame["observed"] for frame in selected) / count,
        "control_percent": 100.0 * sum(frame["control"] for frame in selected) / count,
        "invalid_reason_frames": dict(invalid_reason),
        "invalid_reason_percent": {key: 100.0 * value / count
                                   for key, value in invalid_reason.items()},
        "not_used_when_false": dict(blocked),
        "used_when_estimator_invalid": dict(released),
        "mean_omega": float(np.mean([frame["omega"] for frame in selected if frame["est_valid"]]))
        if est_valid else 0.0,
        "lateral_residual_p50": float(np.median(
            [frame["lateral_residual"] for frame in selected if frame["est_valid"]])) if est_valid else 0.0,
    }


def load_plates(model, kind, sim_t, targets_x, omega, amplitude, period):
    root, yaw = target_pose(kind, sim_t, targets_x=targets_x, amplitude=amplitude,
                            period=period, omega=omega)
    return armor_world(model, root, yaw)


def quat_to_axes(q):
    x, y, z, w = q
    matrix = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    return matrix


def solve_ray_plate(origin, velocity, gravity, plate):
    """Return (t_impact, point, w, h, dnorm, facing) or None for one plate plane."""
    def state(t):
        point = origin + velocity * t + 0.5 * gravity * t * t
        return point, float(np.dot(point - plate["center"], plate["normal"]))

    lo, hi = 0.0, 0.30
    _, s_lo = state(lo)
    _, s_hi = state(hi)
    if s_lo * s_hi > 0:
        return None
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if state(mid)[1] * s_lo > 0:
            lo = mid
        else:
            hi = mid
    t = 0.5 * (lo + hi)
    point, dnorm = state(t)
    rel = point - plate["center"]
    w = float(np.dot(rel, plate["axis_w"]))
    h = float(np.dot(rel, plate["axis_h"]))
    direction = velocity + gravity * t
    direction = direction / np.linalg.norm(direction)
    facing = float(np.dot(plate["normal"], -direction))
    return t, point, w, h, dnorm, facing


def shot_analysis(run, frames, gt, attempts, timebase, model, sim_cfg, replay):
    targets_x = sim_cfg["targets_x"]
    omega = sim_cfg["rotation_speed"]
    amplitude = sim_cfg["translation_amplitude"]
    period = sim_cfg["translation_period"]
    launches, impacts = {}, {}
    for row in jsonl(run / "hits.jsonl"):
        if row.get("event") == "launch":
            launches[row["shot_id"]] = row
        elif row.get("event") == "impact":
            impacts[row["shot_id"]] = row
    mono0 = timebase["mono_at_sim_zero"] if timebase else None
    frame_list = frames
    frame_times = np.asarray([frame["t"] for frame in frame_list])
    shots = []
    for stem, window in attempts.items():
        slot = SCENE_SLOT[window["scene"]]
        if window["scene"] != "rotation":
            continue
        for shot_id, launch in launches.items():
            if launch.get("selected") != slot:
                continue
            mono = launch["t"] + mono0 if mono0 is not None else None
            if mono is None or not (window["start"] <= mono <= window["stop"]):
                continue
            impact = impacts.get(shot_id)
            gravity = np.asarray(launch.get("gravity", [0, -9.81, 0]), dtype=float)
            origin = np.asarray(launch["origin"], dtype=float)
            velocity = np.asarray(launch["velocity"], dtype=float)
            row = {"shot_id": shot_id, "stem": stem, "launch_t": launch["t"],
                   "launch_mono": mono, "gravity": gravity.tolist()}
            if impact is not None:
                row["impact_t"] = impact.get("t")
                row["impact_kind"] = impact.get("kind")
                row["impact_second"] = (impact.get("t") or 0.0) - launch["t"]
                row["impact_point"] = impact.get("point")
                row["impact_local"] = impact.get("local")
            # decision-time aim frame: most recent processed control frame at/just before launch
            index = int(np.searchsorted(frame_times, mono + 0.012, side="right")) - 1
            best = None
            for candidate in range(index, max(-1, index - 12), -1):
                if 0 <= candidate < len(frame_list) and frame_list[candidate]["control"]:
                    best = frame_list[candidate]
                    break
            if best is not None:
                row.update({"decision_i": best["i"], "decision_t": best["t"],
                            "decision_age_ms": best["age_ms"],
                            "decision_rotation_used": best["rotation_used"],
                            "decision_rotation_reason": best["reason"],
                            "decision_diagnostic": best["diagnostic"],
                            "decision_phase": best["phase"],
                            "decision_impact_facing": best["impact_facing"],
                            "decision_latency_ms": 1000.0 * (mono - best["t"])})
            # GT plate reconstruction at impact and launch
            if impact is not None and row.get("impact_t") is not None:
                t_impact = impact["t"]
                plates = load_plates(model, slot, t_impact, targets_x, omega, amplitude, period)
                best_plate = None
                for index, plate in enumerate(plates):
                    solution = solve_ray_plate(origin, velocity, gravity, plate)
                    if solution is None:
                        continue
                    t_cross, point, w, h, dnorm, facing = solution
                    score = float(np.hypot(w / plate["half_w"], h / plate["half_h"]))
                    if best_plate is None or score < best_plate[0]:
                        best_plate = (score, index, w, h, dnorm, t_cross, facing,
                                      plate["center"].copy(), plate["axis_w"].copy())
                if best_plate is not None:
                    score, index, w, h, dnorm, t_cross, facing, center, axis_w = best_plate
                    row.update({"origin_map": bevy_to_map(origin).tolist(),
                                "gt_plate": index, "gt_w": w, "gt_h": h,
                                "gt_dnorm": dnorm, "gt_facing": facing,
                                "gt_plate_score": score,
                                "gt_tof": t_cross,
                                "gt_range": float(np.linalg.norm(center - origin)),
                                "gt_w_deg": math.degrees(math.atan2(w, max(1e-6, np.linalg.norm(center - origin)))),
                                "gt_h_deg": math.degrees(math.atan2(h, max(1e-6, np.linalg.norm(center - origin)))),
                                "gt_center": center.tolist()})
            shots.append(row)
    return {"shots": shots}


def calibrate_native_offset(frames, gt, model, sim_cfg):
    """Native aim frame (muzzle-origin, map-aligned axes) -> map offset.

    Runtime position = R_imu * (c2g * p_cam + t_c2g) = target - muzzle in map-aligned
    axes (verified on static sessions to <1 mm).  The muzzle/origin offset is constant
    while the gimbal pitch is steady, so estimate it as the robust median of
    (nearest GT plate - odom - native position) over fresh observations in the scored
    windows.  Only used to put replay predictions and GT into one frame; the same
    offset is applied to baseline and candidate runs, so A/B deltas are unaffected.
    """
    targets_x = sim_cfg["targets_x"]
    omega = sim_cfg["rotation_speed"]
    amplitude = sim_cfg["translation_amplitude"]
    period = sim_cfg["translation_period"]
    samples = []
    for frame in frames:
        if "raw_position" not in frame or not frame.get("fed_observation"):
            continue
        truth = gt_nearest(gt, frame["capture_t"])
        if truth is None:
            continue
        sim_t = frame["capture_t"] - (calibrate_native_offset.mono0 or 0.0)
        plates = load_plates(model, 2, sim_t, targets_x, omega, amplitude, period)
        native = np.asarray(frame["raw_position"], dtype=float)
        rel = np.asarray([bevy_to_map(plate["center"]) - truth["odom"] for plate in plates])
        nearest = int(np.argmin(np.linalg.norm(rel - native, axis=1)))
        delta = rel[nearest] - native
        if np.linalg.norm(delta) < 0.6:
            samples.append(delta)
    if not samples:
        return np.zeros(3), 0
    samples = np.asarray(samples)
    return np.median(samples, axis=0), len(samples)


def prediction_error(shots, replay, gt, model, sim_cfg, native_offset):
    """Replay-estimator prediction error at each shot's impact, GT referenced."""
    targets_x = sim_cfg["targets_x"]
    omega = sim_cfg["rotation_speed"]
    amplitude = sim_cfg["translation_amplitude"]
    period = sim_cfg["translation_period"]
    if replay is None:
        return {"n": 0, "note": "no replay csv"}
    rows = replay["rows"]
    times = replay["times"]
    lead = 0.005 + 0.045
    out = []
    for shot in shots:
        if "impact_t" not in shot or "decision_t" not in shot:
            continue
        index = int(np.searchsorted(times, shot["decision_t"], side="right")) - 1
        if index < 0:
            out.append({"shot_id": shot["shot_id"], "invalid": 1})
            continue
        estimate = rows[index]
        if not estimate["valid"]:
            out.append({"shot_id": shot["shot_id"], "invalid": 1})
            continue
        impact_t = shot["impact_t"]
        image_age = shot["decision_age_ms"] / 1000.0
        flight = shot["impact_second"]
        from_anchor = (shot["decision_t"] - estimate["anchor_t"]) + image_age + lead + flight
        slot = best_slot_py(estimate, from_anchor)
        facing = facing_value(estimate, from_anchor, slot)
        center = slot_center_py(estimate, from_anchor, slot)
        predicted_map = bevy_to_map(center) + native_offset
        origin = np.asarray(shot["origin_map"])
        direction = predicted_map - origin
        direction = direction / np.linalg.norm(direction)
        plates = load_plates(model, 2, impact_t, targets_x, omega, amplitude, period)
        best = None
        for plate in plates:
            gt_map = bevy_to_map(plate["center"])
            error = predicted_map - gt_map
            axis_w = bevy_to_map(plate["center"] + plate["axis_w"]) - gt_map
            axis_h = bevy_to_map(plate["center"] + plate["axis_h"]) - gt_map
            normal = bevy_to_map(plate["center"] + plate["normal"]) - gt_map
            w = float(np.dot(error, axis_w))
            h = float(np.dot(error, axis_h))
            d = float(np.dot(error, normal))
            distance = float(np.linalg.norm(error))
            if best is None or distance < best[0]:
                best = (distance, w, h, d, normal, plate)
        distance, w, h, d, normal, plate = best
        gt_facing = float(np.dot(normal, -direction))
        out.append({"shot_id": shot["shot_id"], "invalid": 0,
                    "w": w, "h": h, "d": d, "dist": distance,
                    "facing_pred": facing, "facing_gt": gt_facing,
                    "facing_error": abs(facing - gt_facing),
                    "horizon": image_age + lead + flight + (shot["decision_t"] - estimate["anchor_t"]),
                    "image_age": image_age, "flight": flight,
                    "omega": estimate["omega"], "phase_residual": estimate["phase_residual"],
                    "lateral_residual": estimate["lateral_residual"]})
    return {"n": len(out), "rows": out}


# --- minimal re-implementation of the public RotationEstimate accessors (geometry only,
#     used for offline scoring; the estimator itself is always the real C++ code) ---
def slot_center_py(estimate, dt, slot):
    phase = estimate["phase"] + estimate["omega"] * dt + slot * math.pi / 2.0
    los = np.array([estimate["los_x"], estimate["los_y"], 0.0])
    lateral = np.array([estimate["lat_x"], estimate["lat_y"], 0.0])
    offset = -math.cos(phase) * los + math.sin(phase) * lateral
    offset[2] = 0.0
    center = np.array([estimate["cx"], estimate["cy"], estimate["cz"]])
    center = center + estimate["radius"] * offset
    center[2] += estimate["h%d" % slot]
    return center


def slot_normal_py(estimate, dt, slot):
    phase = estimate["phase"] + estimate["omega"] * dt + slot * math.pi / 2.0
    los = np.array([estimate["los_x"], estimate["los_y"], 0.0])
    lateral = np.array([estimate["lat_x"], estimate["lat_y"], 0.0])
    normal = -math.cos(phase) * los + math.sin(phase) * lateral
    normal[2] = 0.0
    return normal


def facing_value(estimate, dt, slot):
    center = slot_center_py(estimate, dt, slot)
    norm = np.linalg.norm(center)
    if norm < 1e-6:
        return -1.0
    return float(np.dot(slot_normal_py(estimate, dt, slot), -center / norm))


def best_slot_py(estimate, dt):
    best, best_facing = 0, -2.0
    for slot in range(4):
        value = facing_value(estimate, dt, slot)
        if value > best_facing:
            best, best_facing = slot, value
    return best


def load_replay(path):
    if path is None:
        return None
    path = Path(path)
    if not path.exists():
        return None
    rows = []
    with open(path) as fh:
        header = fh.readline().strip().split(",")
        for line in fh:
            fields = line.rstrip("\n").split(",")
            if len(fields) != len(header):
                continue
            row = {}
            for key, value in zip(header, fields):
                if key in ("reason",):
                    row[key] = value
                elif key in ("obs", "valid", "samples", "slots", "size", "last_slot"):
                    row[key] = int(float(value))
                else:
                    row[key] = float(value)
            rows.append(row)
    return {"rows": rows, "times": np.asarray([row["t"] for row in rows])}


def estimate_offset_placeholder():
    return np.zeros(3)


def main(args):
    run = Path(args.run).resolve()
    run_json = json.loads((run / "run.json").read_text())
    toml = parse_toml_scalars(run / "config.toml")
    sim_cfg = {
        "targets_x": float(toml.get("training.targets_x", -6.5)),
        "rotation_speed": float(toml.get("training.rotation_speed", 2.0)),
        "translation_amplitude": float(toml.get("training.translation_amplitude", 0.5)),
        "translation_period": float(toml.get("training.translation_period", 4.0)),
    }
    attempts = {}
    for entry in run_json.get("attempts") or []:
        if "scene" not in entry or "score" not in entry:
            continue
        attempts[entry.get("stem") or entry["scene"] + "_" + str(entry["attempt"])] = {
            "scene": entry["scene"], "attempt": int(entry["attempt"]),
            "score": entry["score"], "status": entry.get("status", "ok")}
    window_map = windows(run, run_json)
    for stem, window in window_map.items():
        if stem in attempts:
            attempts[stem].update({"start": window["start"], "stop": window["stop"]})
    model = VehicleModel()
    gt = load_gt(run)
    frames = load_frames(run)
    timebase, launches, impacts = estimate_timebase(gt, run, list(attempts.values()))
    replay = load_replay(args.replay_csv)
    calibrate_native_offset.mono0 = timebase["mono_at_sim_zero"] if timebase else 0.0
    if args.extract_out and timebase is not None:
        try:
            subprocess.run([sys.executable, str(Path(__file__).parent / "extract_observations.py"),
                            str(run), "--out", args.extract_out], check=True)
        except Exception as error:  # noqa: BLE001
            print("warning: extraction failed:", error, file=sys.stderr)
    result = {"run": str(run), "timebase": timebase, "sim": sim_cfg,
              "attempts": {}, "session": {}}
    # whole-session diagnostics
    result["session"]["gap"] = {key: value for key, value in control_gap_report(frames).items()
                                if key not in ("weights", "runs")}
    result["session"]["rotation"] = rotation_coverage_report(frames)
    # per attempt
    for stem, attempt in attempts.items():
        if "start" not in attempt:
            continue
        score = attempt["score"]
        seconds = score.get("test_seconds") or (attempt["stop"] - attempt["start"])
        gap = control_gap_report(frames, attempt["start"], attempt["stop"])
        coverage = rotation_coverage_report(frames, attempt["start"], attempt["stop"])
        shots = shot_analysis(run, frames, gt, {stem: attempt}, timebase, model, sim_cfg, replay)
        native_offset, native_offset_samples = calibrate_native_offset(
            [frame for frame in frames if attempt["start"] <= frame["capture_t"] <= attempt["stop"]],
            gt, model, sim_cfg)
        prediction = prediction_error(shots["shots"], replay, gt, model, sim_cfg,
                                      native_offset)
        dps = score.get("dps", 0.0)
        hits, total = score.get("hits", 0), score.get("shots", 0)
        duty = gap.get("control_duty", 0.0)
        dps_per_control_second = dps / duty if duty > 0 else 0.0
        reason_dps = {key: dps_per_control_second * value / seconds
                      for key, value in gap.get("frame_attribution_s", {}).items()}
        accuracy_loss = dps * (1 - hits / total) / (hits / total) if hits else 0.0
        result["attempts"][stem] = {
            "scene": attempt["scene"], "score": score, "seconds": seconds,
            "control_duty": duty,
            "gap": {key: value for key, value in gap.items() if key not in ("weights", "runs")},
            "rotation": coverage,
            "dps_accounting": {
                "dps": dps, "dps_per_control_second": dps_per_control_second,
                "coverage_loss_dps": dps_per_control_second * (1 - duty),
                "accuracy_loss_dps": accuracy_loss,
                "cap_dps": args.cap_dps,
                "headroom_to_cap_dps": args.cap_dps - dps,
                "gap_time_fraction": 1 - duty,
                "reason_dps": reason_dps,
            },
            "shots": shots["shots"],
            "native_offset_m": native_offset.tolist(),
            "native_offset_samples": native_offset_samples,
            "prediction": prediction,
        }
    out = Path(args.out) if args.out else None
    if out:
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=1, ensure_ascii=False))
        print("wrote", out)
    # console summary
    print("timebase:", json.dumps(timebase))
    for stem, attempt in result["attempts"].items():
        gap, cov = attempt["gap"], attempt["rotation"]
        print("=" * 70)
        print(stem, "dps", attempt["score"].get("dps"), "hits/shots",
              attempt["score"].get("hits"), "/", attempt["score"].get("shots"))
        print(" control duty %.2f%%  gap %.2fs  runs %d" %
              (100 * attempt["control_duty"], gap.get("gap_time_s", 0), gap.get("gap_runs", 0)))
        print(" gap histogram:", gap.get("gap_histogram"))
        print(" gap time histogram:", gap.get("gap_histogram_time_s"))
        print(" rotation_used %.2f%%  est_valid %.2f%%  observed %.2f%%" %
              (cov["rotation_used_percent"], cov["est_valid_percent"], cov["observed_percent"]))
        print(" invalid reasons:", cov["invalid_reason_frames"])
        print(" not used when false:", cov["not_used_when_false"])
        print(" dps accounting:", json.dumps(attempt["dps_accounting"], indent=1))
        print(" top gaps:", json.dumps(gap.get("top_gaps", [])[:6], indent=1)[:2000])
        kinds = Counter(shot.get("impact_kind") for shot in attempt["shots"])
        print(" shots:", len(attempt["shots"]), "kinds:", dict(kinds))
        rot = Counter(shot.get("decision_rotation_used") for shot in attempt["shots"])
        print(" shots by decision rotation_used:", dict(rot))
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("run")
    parser.add_argument("--out", required=True)
    parser.add_argument("--replay-csv", default=None)
    parser.add_argument("--extract-out", default=None)
    parser.add_argument("--cap-dps", type=float, default=91.4)
    cli = parser.parse_args()
    sys.exit(main(cli))
