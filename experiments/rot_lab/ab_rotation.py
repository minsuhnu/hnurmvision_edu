"""Offline A/B harness for the rotation estimator (real C++ estimator, recorded sessions).

For every configuration it replays the exact observation stream through the real
RotationEstimator (experiments/rot_lab/replay_rotation_env.cpp) and scores:

  coverage      estimator validity + latch coverage emulated through the runtime's
                update_lightbar_track()/lesson05 selection logic (aim_emulator.py)
  reasons       invalid-frame reason histogram (last_reason)
  fit quality   phase_residual, lateral_residual, omega error (rotation sessions)
  prediction    GT-free: model predicts the plate that will be observed 0.245 s later
                (image age + aim lead + ballistic flight); reported as lateral/vertical
                error of the *best-facing* predicted slot against that future observation
  aim           GT-referenced per-shot aim error: emulated aim point at each recorded
                launch vs the reconstructed GT plate centre at impact (gt_armor.py),
                decomposed into the plate width/height axes.  A single per-session
                native->world offset is calibrated on the baseline and reused for every
                configuration, so A/B deltas are unaffected by the nuisance offset.

Negative protection: the same metrics are computed for static/translation sessions where
rotation coverage must NOT increase (only the recorded estimator validity matters there).

Usage:
  python3 experiments/rot_lab/ab_rotation.py --bin /tmp/rot_lab_bin/replay_w7 \
      --out /tmp/rot_lab/ab_rotation.json [--configs file.json]

Configuration format: {"name": {"ENV_VAR": "value", ...}, ...}
"""
import argparse
import json
import math
import os
import subprocess
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, "/home/minsu/RM/hnurmvision_edu/experiments/round13")
import extract_observations as extract  # noqa: E402
from aim_emulator import (RuntimeAimEmulator, aim_point, best_slot,  # noqa: E402
                          facing, load_replay_csv, slot_center, slot_normal)
from gt_armor import VehicleModel, armor_world, target_pose  # noqa: E402

BASE_DIR = Path("/tmp/rm-base-matrix")
LAB = Path("/tmp/rot_lab")
MONO0 = {"opencv_rotation": 1861.3500751413897,
         "opencv_near": 1694.0, "opencv_far": 1751.0, "opencv_translation": 1809.0}
SESSIONS = {"opencv_rotation": "rot", "opencv_near": "near", "opencv_far": "far",
            "opencv_translation": "trans"}
BEVY_TO_MAP_MAT = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
MAP_TO_BEVY_MAT = BEVY_TO_MAP_MAT.T


def bevy_to_map(vector):
    return BEVY_TO_MAP_MAT @ np.asarray(vector, dtype=float)


def map_to_bevy(vector):
    return MAP_TO_BEVY_MAT @ np.asarray(vector, dtype=float)


def run_replay(binary, session, tag, env_overrides):
    prefix = LAB / (SESSIONS[session] + "_obs")
    out_csv = LAB / ("est_%s_%s.csv" % (SESSIONS[session], tag))
    env = dict(os.environ)
    env.update({key: str(value) for key, value in env_overrides.items()})
    command = [str(binary), str(prefix) + ".txt", "--params",
               str(LAB / (SESSIONS[session] + "_params.txt")), "--out", str(out_csv)]
    subprocess.run(command, check=True, env=env, stdout=subprocess.DEVNULL,
                   stderr=subprocess.DEVNULL)
    return load_replay_csv(out_csv)


def load_frames(session):
    return [json.loads(line) for line in
            open(LAB / (SESSIONS[session] + "_frames.jsonl"))]


def load_windows(session):
    meta = json.load(open(LAB / (SESSIONS[session] + "_windows.json")))
    return meta


def session_windows(session):
    """Scored windows (capture_t ranges) for a session from run.json actions."""
    run = json.loads((BASE_DIR / session / "run.json").read_text())
    out = {}
    for action in run.get("actions") or []:
        purpose = action.get("purpose", "")
        if "(" not in purpose:
            continue
        stem = purpose.split("(")[1].rstrip(")")
        kind = purpose.split(" ")[0]
        if kind in ("start", "stop"):
            out.setdefault(stem, {})[kind] = action["t"]
    windows = {}
    for stem, value in out.items():
        if "start" in value and "stop" in value:
            windows[stem] = (value["start"] + 0.05, value["stop"] - 0.05)
    return windows


def planes(window_map):
    return [(stem, start, stop) for stem, (start, stop) in sorted(window_map.items())]


def invalid_stats(estimates, frames, window_map):
    frames_by_capture = [frame for frame in frames if frame.get("fed_observation")]
    assert len(frames_by_capture) == len(estimates), (len(frames_by_capture), len(estimates))
    in_window = [False] * len(frames_by_capture)
    for stem, (start, stop) in window_map.items():
        for index, frame in enumerate(frames_by_capture):
            if start <= frame["capture_t"] <= stop:
                in_window[index] = True
    reasons = Counter()
    phase_residuals, lateral_residuals, omegas = [], [], []
    valid_all = 0
    valid_window = 0
    for index, estimate in enumerate(estimates):
        if estimate["valid"] == 1:
            valid_all += 1
            if in_window[index]:
                valid_window += 1
            phase_residuals.append(estimate["phase_residual"])
            lateral_residuals.append(estimate["lateral_residual"])
            omegas.append(estimate["omega"])
        elif in_window[index]:
            reasons[estimate["reason"]] += 1
    window_total = sum(in_window)
    return {
        "obs_frames": len(estimates),
        "valid_percent": 100.0 * valid_all / max(1, len(estimates)),
        "window_obs_frames": window_total,
        "window_valid_percent": 100.0 * valid_window / max(1, window_total),
        "window_invalid_reasons": dict(reasons),
        "phase_residual_p50": float(np.median(phase_residuals)) if phase_residuals else 0.0,
        "phase_residual_p90": float(np.percentile(phase_residuals, 90)) if phase_residuals else 0.0,
        "lateral_residual_p50": float(np.median(lateral_residuals)) if lateral_residuals else 0.0,
        "omega_abs_p50": float(np.median(np.abs(omegas))) if omegas else 0.0,
    }


def coverage_stats(estimates, frames, windows, latch_s, nominal_lead=0.22, hysteresis=0.10):
    obs_rows = [frame for frame in frames if frame.get("fed_observation")]
    est_by_t = {round(frame["capture_t"], 6): estimate
                for frame, estimate in zip(obs_rows, estimates)}
    emulator = RuntimeAimEmulator(frames, est_by_t, latch_s, nominal_lead, hysteresis)
    covered = sum(1 for state in emulator.current if state is not None)
    result = {"latch_coverage_percent": 100.0 * covered / max(1, len(frames))}
    per_window = {}
    for stem, (start, stop) in windows.items():
        total = control = covered_control = used = 0
        for frame, state in zip(frames, emulator.current):
            if not (start <= frame["capture_t"] <= stop):
                continue
            total += 1
            if frame["control"]:
                control += 1
                if state is not None:
                    covered_control += 1
                if state is not None:
                    used += 1
        per_window[stem] = {
            "frames": total,
            "control": control,
            "rotation_coverage_percent": 100.0 * used / max(1, control),
        }
    result["windows"] = per_window
    # mean omega over latched estimates inside the window
    return result, emulator


def prediction_stats(estimates, frames, horizon=0.245):
    obs_rows = [frame for frame in frames if frame.get("fed_observation")]
    times = np.asarray([frame["capture_t"] for frame in obs_rows])
    lat_errors, ver_errors, used_indices = [], [], []
    for index, estimate in enumerate(estimates):
        if estimate["valid"] != 1:
            continue
        target_t = times[index] + horizon
        j = int(np.searchsorted(times, target_t))
        if j >= len(times):
            continue
        if j > 0 and abs(times[j - 1] - target_t) < abs(times[j] - target_t):
            j -= 1
        if not (0.18 <= times[j] - times[index] <= 0.32):
            continue
        future = np.asarray(obs_rows[j]["raw_position"], dtype=float)
        dt = times[j] - estimate["anchor_t"]
        best = None
        for slot in range(4):
            center = slot_center(estimate, dt, slot)
            normal = np.array([-math.cos(estimate["phase"] + estimate["omega"] * dt + slot * math.pi / 2)
                               * estimate["los_x"] + math.sin(estimate["phase"] + estimate["omega"] * dt
                                                             + slot * math.pi / 2) * estimate["lat_x"],
                               -math.cos(estimate["phase"] + estimate["omega"] * dt + slot * math.pi / 2)
                               * estimate["los_y"] + math.sin(estimate["phase"] + estimate["omega"] * dt
                                                             + slot * math.pi / 2) * estimate["lat_y"],
                               0.0])
            norm = np.linalg.norm(center)
            face = float(normal @ (-center / norm)) if norm > 1e-6 else -2.0
            if best is None or face > best[0]:
                best = (face, center)
        center = best[1]
        los = np.array([estimate["los_x"], estimate["los_y"], 0.0])
        lat = np.array([estimate["lat_x"], estimate["lat_y"], 0.0])
        delta = future - center
        lat_errors.append(float(delta @ lat))
        ver_errors.append(float(delta[2]))
        used_indices.append(index)
    lat_errors = np.asarray(lat_errors)
    ver_errors = np.asarray(ver_errors)
    if len(lat_errors) == 0:
        return {"n": 0}
    return {
        "n": int(len(lat_errors)),
        "lateral_abs_p50_mm": float(np.percentile(np.abs(lat_errors), 50) * 1000),
        "lateral_abs_p90_mm": float(np.percentile(np.abs(lat_errors), 90) * 1000),
        "lateral_within30_mm_percent": float(np.mean(np.abs(lat_errors) < 0.03) * 100),
        "vertical_abs_p50_mm": float(np.percentile(np.abs(ver_errors), 50) * 1000),
        "vertical_abs_p90_mm": float(np.percentile(np.abs(ver_errors), 90) * 1000),
        "_rows": [[int(i), float(a), float(b)] for i, a, b in
                  zip(used_indices, lat_errors, ver_errors)],
    }


# ---- GT-referenced per-shot aim error -------------------------------------------------
class GroundTruth:
    def __init__(self, session):
        run = BASE_DIR / session
        self.run = run
        self.model = VehicleModel()
        self.frames = [json.loads(line) for line in open(LAB / (SESSIONS[session] + "_frames.jsonl"))]
        rows = []
        for line in open(run / "gt.jsonl"):
            row = json.loads(line)
            tf = row.get("tf") or {}
            if "odom" not in tf:
                continue
            rows.append({"recv": row.get("recv", 0.0),
                         "odom": np.asarray(tf["odom"][:3], dtype=float)})
        rows.sort(key=lambda item: item["recv"])
        self.recv = np.asarray([row["recv"] for row in rows]) if rows else np.empty(0)
        self.odom = np.asarray([row["odom"] for row in rows]) if rows else np.empty((0, 3))
        self.toml = extract.load_tracking_params(run)[0]
        toml_values = {}
        for line in (run / "config.toml").read_text().splitlines():
            stripped = line.split("#", 1)[0].strip()
            if "=" in stripped and not stripped.startswith("["):
                key, value = stripped.split("=", 1)
                try:
                    toml_values[key.strip()] = float(value.strip())
                except ValueError:
                    pass
        self.targets_x = toml_values.get("targets_x", -6.5)
        self.omega = toml_values.get("rotation_speed", 2.0)
        self.amplitude = toml_values.get("translation_amplitude", 0.5)
        self.period = toml_values.get("translation_period", 4.0)
        self.mono0 = MONO0.get(session, 0.0)

    def plates_bevy(self, sim_t):
        root, yaw = target_pose(2, sim_t, targets_x=self.targets_x,
                                amplitude=self.amplitude, period=self.period, omega=self.omega)
        return armor_world(self.model, root, yaw)

    def gimbal_origin(self, monotonic):
        if not len(self.recv):
            return np.zeros(3)
        index = int(np.searchsorted(self.recv, monotonic)) - 1
        index = min(max(index, 0), len(self.odom) - 1)
        return self.odom[index]


def load_tracking_latch():
    params, _ = extract.load_tracking_params(BASE_DIR / "opencv_rotation")
    return float(params.get("latch_s", 0.25)), float(params.get("nominal_radius", 0.21))


def shot_records(session, frames):
    run = BASE_DIR / session
    launches, impacts = {}, {}
    for line in open(run / "hits.jsonl"):
        row = json.loads(line)
        if row.get("event") == "launch":
            launches[row["shot_id"]] = row
        elif row.get("event") == "impact":
            impacts[row["shot_id"]] = row
    return launches, impacts


def native_offset_from_observations(session, gt):
    obs_rows = [frame for frame in gt.frames if frame.get("fed_observation")
                and "raw_position" in frame]
    samples = []
    for frame in obs_rows:
        sim_t = frame["capture_t"] - gt.mono0
        plates = gt.plates_bevy(sim_t)
        odom = gt.gimbal_origin(frame["capture_t"])
        native = np.asarray(frame["raw_position"])
        rel = [bevy_to_map(plate["center"]) - odom for plate in plates]
        nearest = min(rel, key=lambda vector: np.linalg.norm(vector - native))
        delta = nearest - native
        if np.linalg.norm(delta) < 0.5:
            samples.append(delta)
    return np.median(np.asarray(samples), axis=0)


def shot_set_errors(session, estimates, gt, emulator, window_map, native_offset=None):
    """GT-referenced geometry error of the whole predicted 4-slot plate set.

    For every recorded launch in a scored window the emulator produces the runtime's four
    predicted slot centres at the impact instant; the GT plate set is reconstructed with
    gt_armor.  The two sets are matched by optimal one-to-one assignment (4! = 24), which
    is independent of the runtime's slot-selection hysteresis; w/h/normal errors are then
    measured in each GT plate's own axes.  A single native->world translation is
    calibrated on the baseline configuration and shared by all A/B configs.
    """
    import itertools
    if native_offset is None:
        native_offset = native_offset_from_observations(session, gt)
    else:
        native_offset = np.asarray(native_offset, dtype=float)
    frames = gt.frames
    frame_times = np.asarray([frame["t"] for frame in frames])
    launches, impacts = shot_records(session, frames)
    rows = []
    for shot_id, launch in launches.items():
        if launch.get("selected") != 2:
            continue
        monotonic = launch["t"] + gt.mono0
        if not any(start <= monotonic <= stop for start, stop in window_map.values()):
            continue
        impact = impacts.get(shot_id)
        if impact is None:
            continue
        flight = impact["t"] - launch["t"]
        index = int(np.searchsorted(frame_times, monotonic + 0.012)) - 1
        decision = None
        for candidate in range(index, max(-1, index - 12), -1):
            if 0 <= candidate < len(frames) and frames[candidate]["control"]:
                decision = candidate
                break
        if decision is None:
            continue
        state, preferred = emulator.state_at(decision)
        if state is None:
            rows.append({"shot_id": shot_id, "valid": 0})
            continue
        frame = frames[decision]
        from_anchor = (frame["t"] - state["anchor_t"]) + frame["age_ms"] / 1000.0 + 0.05 + flight
        centers = [np.asarray(slot_center(state, from_anchor, slot)) for slot in range(4)]
        normals = [np.asarray(slot_normal(state, from_anchor, slot)) for slot in range(4)]
        rows.append({"shot_id": shot_id, "valid": 1, "centers": centers,
                     "normals": normals, "impact_t": impact["t"],
                     "frame_t": frame["t"],
                     "impact_kind": impact["kind"]})
    if not rows:
        return {"n_shots": 0, "n_valid": 0}
    # GT native frame: GT plate (map) - gimbal origin - measured muzzle offset.  The same
    # offset vector is used for the model prediction and for GT, so the absolute frame
    # cancels; both are in the native aim frame (map-aligned axes).
    w_errors, h_errors, d_errors, normal_errors = [], [], [], []
    for row in rows:
        if not row["valid"]:
            continue
        odom = gt.gimbal_origin(row.get("frame_t", row["impact_t"] + gt.mono0))
        plates = gt.plates_bevy(row["impact_t"])
        gt_native = [bevy_to_map(plate["center"]) - odom - native_offset for plate in plates]
        gt_normals = [bevy_to_map(plate["normal"]) for plate in plates]
        best = None
        for permutation in itertools.permutations(range(4)):
            score = sum(np.linalg.norm(row["centers"][permutation[j]] - gt_native[j])
                        for j in range(4))
            if best is None or score < best[0]:
                best = (score, permutation)
        for slot, plate_index in enumerate(best[1]):
            plate = plates[plate_index]
            axis_w = bevy_to_map(plate["axis_w"])
            axis_h = bevy_to_map(plate["axis_h"])
            normal = bevy_to_map(plate["normal"])
            rel = row["centers"][slot] - gt_native[plate_index]
            w_errors.append(float(rel @ axis_w))
            h_errors.append(float(rel @ axis_h))
            d_errors.append(float(rel @ normal))
            predicted_normal = np.asarray(row["normals"][slot])
            predicted_normal = predicted_normal / max(1e-9, np.linalg.norm(predicted_normal))
            cosine = float(np.clip(predicted_normal @ normal, -1.0, 1.0))
            normal_errors.append(math.acos(cosine))
    w = np.asarray(w_errors)
    h = np.asarray(h_errors)
    n = np.asarray(normal_errors)
    kinds = Counter(row.get("impact_kind") for row in rows)
    return {
        "n_shots": len(rows), "n_valid": int(sum(1 for row in rows if row["valid"])),
        "w_abs_p50_mm": float(np.percentile(np.abs(w), 50) * 1000),
        "w_abs_p90_mm": float(np.percentile(np.abs(w), 90) * 1000),
        "h_abs_p50_mm": float(np.percentile(np.abs(h), 50) * 1000),
        "h_abs_p90_mm": float(np.percentile(np.abs(h), 90) * 1000),
        "d_abs_p50_mm": float(np.percentile(np.abs(d_errors), 50) * 1000),
        "normal_error_deg_p50": float(np.degrees(np.median(n))),
        "normal_error_deg_p90": float(np.degrees(np.percentile(n, 90))),
        "w_mean_mm": float(w.mean() * 1000), "h_mean_mm": float(h.mean() * 1000),
        "impact_kinds": dict(kinds),
        "native_offset": np.asarray(native_offset).tolist() if native_offset is not None else None,
    }
    w = np.asarray(w_errors)
    h = np.asarray(h_errors)
    f = np.asarray(facing_errors)
    kinds = Counter(row.get("impact_kind") for row in rows)
    return {
        "n_shots": len(rows), "n_valid": int(len(w)),
        "w_abs_p50_mm": float(np.percentile(np.abs(w), 50) * 1000),
        "w_abs_p90_mm": float(np.percentile(np.abs(w), 90) * 1000),
        "h_abs_p50_mm": float(np.percentile(np.abs(h), 50) * 1000),
        "h_abs_p90_mm": float(np.percentile(np.abs(h), 90) * 1000),
        "w_mean_mm": float(w.mean() * 1000), "h_mean_mm": float(h.mean() * 1000),
        "facing_error_deg_p50": float(np.degrees(np.median(f))),
        "facing_error_deg_p90": float(np.degrees(np.percentile(f, 90))),
        "impact_kinds": dict(kinds),
        "native_offset": calibration,
        "_native_offset": native_offset.tolist(),
    }


def evaluate_session(session, binary, tag, env_overrides, latch_s, native_offset_by_session):
    estimates = run_replay(binary, session, tag, env_overrides)
    frames = load_frames(session)
    window_map = session_windows(session)
    invalid = invalid_stats(estimates, frames, window_map)
    coverage, emulator = coverage_stats(estimates, frames, window_map, latch_s)
    result = {"session": session, "config": tag, "invalid": invalid,
              "coverage": coverage}
    if session == "opencv_rotation":
        result["prediction"] = prediction_stats(estimates, frames)
        gt = GroundTruth(session)
        result["aim"] = shot_set_errors(session, estimates, gt, emulator, window_map,
                                        native_offset_by_session.get(session))
        if result["aim"].get("native_offset") is not None and \
                session not in native_offset_by_session:
            native_offset_by_session[session] = result["aim"]["native_offset"]
    return result


def main(args):
    config_path = Path(args.configs) if args.configs else HERE / "ab_configs.json"
    configs = json.loads(config_path.read_text())
    rotation = json.loads((LAB / "rot_windows.json").read_text())
    latch_s = float(rotation["params"].get("latch_s", 0.45))
    native_offset_by_session = {}
    results = defaultdict(dict)
    for tag, env_overrides in configs.items():
        for session in SESSIONS:
            entry = evaluate_session(session, args.bin, tag, env_overrides, latch_s,
                                     native_offset_by_session)
            results[tag][session] = entry
            print("[%s] %s valid=%.2f%% window_valid=%.2f%% phase_p50=%.4f pred_lat_p50=%s" % (
                tag, session, entry["invalid"]["valid_percent"],
                entry["invalid"]["window_valid_percent"],
                entry["invalid"]["phase_residual_p50"],
                entry.get("prediction", {}).get("lateral_abs_p50_mm", "-")))
    # Paired prediction comparison against the baseline on frames valid in BOTH configs.
    base = results.get("base", {}).get("opencv_rotation", {}).get("prediction", {})
    base_rows = {row[0]: (row[1], row[2]) for row in base.get("_rows", [])}
    for tag, sessions in results.items():
        if tag == "base":
            continue
        prediction = sessions.get("opencv_rotation", {}).get("prediction", {})
        rows = prediction.get("_rows", [])
        if not base_rows or not rows:
            continue
        pairs = [(base_rows[index], (lat, ver)) for index, lat, ver in rows
                 if index in base_rows]
        if not pairs:
            continue
        base_lat = np.asarray([abs(pair[0][0]) for pair in pairs])
        new_lat = np.asarray([abs(pair[1][0]) for pair in pairs])
        base_ver = np.asarray([abs(pair[0][1]) for pair in pairs])
        new_ver = np.asarray([abs(pair[1][1]) for pair in pairs])
        prediction["paired_vs_base"] = {
            "n": len(pairs),
            "base_lat_p50_mm": float(np.percentile(base_lat, 50) * 1000),
            "new_lat_p50_mm": float(np.percentile(new_lat, 50) * 1000),
            "base_lat_p90_mm": float(np.percentile(base_lat, 90) * 1000),
            "new_lat_p90_mm": float(np.percentile(new_lat, 90) * 1000),
            "base_ver_p50_mm": float(np.percentile(base_ver, 50) * 1000),
            "new_ver_p50_mm": float(np.percentile(new_ver, 50) * 1000),
            "improved_lat_percent": float(np.mean(new_lat < base_lat) * 100),
        }
    for sessions in results.values():
        for entry in sessions.values():
            if isinstance(entry.get("prediction"), dict):
                entry["prediction"].pop("_rows", None)
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(results, indent=1, ensure_ascii=False))
        print("wrote", args.out)
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--bin", required=True)
    parser.add_argument("--out", default=None)
    parser.add_argument("--configs", default=None)
    cli = parser.parse_args()
    sys.exit(main(cli))
