"""Offline analysis for one closed-loop bench run directory produced by experiments/bench.py.

Writes summary.json + summary.md next to the run (or to --out).  Evaluation only: this
script reads the recorded logs and the passive /tf ground-truth log; nothing here feeds
the online control path.

What is computed per scored attempt (scene x attempt, with --scene/--attempt filters):
  * score row: shots / hits / accuracy / dps / off_target / test_seconds;
  * coverage: control / observed / shoot_request, tracking phase and diagnostic
    distributions, processing & result-age percentiles, detections-per-frame histogram,
    overwritten frame count and processed FPS (aim.jsonl + timing.jsonl);
  * IO fire gate: how many write frames had can_control / can_fire, and why a
    shoot request was not fired (io.jsonl: valid_input / auto_aim / feedback_fresh /
    prev / settled; settled sub-reasons yaw / pitch / command-jump);
  * GT association (gt.jsonl /tf, map frame): every freshly observed aim frame is
    compared with the nearest active-target armor CENTER, reported as
    (armor_map - odom_map) i.e. relative to the gimbal origin.  A systematic offset is
    reported separately from the residual scatter; command yaw/pitch are compared with
    the GT bearing/elevation (pitch converted through the empirically fitted launch-mount
    convention so the ballistic requirement can be evaluated);
  * ballistics (hits.jsonl): every launch/segment/impact converted from Bevy world to map
    (x_m=-z_b, y_m=-x_b, z_m=y_b); per shot terminal kind (Armor/Body/Environment/
    QueryFailure/Expired/Unresolved), minimum distance of the trajectory to the GT armor
    CENTER, hit/miss classification, and an upper bound for "if aiming error were zero".
    QueryFailure is reported separately and only counted as a *potential* hit (inference:
    the swept query failure point is as close to the armor as real hits are).

Ground-truth frame conventions (verified against a reference run):
  * gt.jsonl /tf entries are child-in-parent transforms; armor_N is the armor CENTER,
    odom is the gimbal origin, both in the map frame;
  * map = (-Bevy z, -Bevy x, Bevy y), so the gimbal-relative armor vector equals the
    training program's IMU-stable target position;
  * gt recv and aim capture_t are CLOCK_MONOTONIC; hits /tf ROS stamps are system time.
    The simulator fixed-step clock t is aligned to monotonic by
      stamp = a*recv + b  (from gt/tf)  and  epoch(t=0) ~= last_tf_stamp - last_diag_t,
    then refined by minimising the distance of Armor impact points to the nearest GT
    armor center (the rotating armor moves ~0.44 m/s, so this pins the offset to ~2 ms).

Usage:
  python3 experiments/analyze_run.py /tmp/runs/20261124_3m_a
  python3 experiments/analyze_run.py RUN --scene rotation --attempt 1
  python3 experiments/analyze_run.py RUN --out /tmp/analysis --json-only
"""
import argparse
import bisect
import json
import math
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

SCENES = {"static": 0, "translation": 1, "rotation": 2}
SCENE_NAMES = {v: k for k, v in SCENES.items()}
SCENE_ORDER = ["static", "translation", "rotation"]
BEVY_TO_MAP = np.array([[0.0, 0.0, -1.0],
                        [-1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0]])
GRAVITY = 9.81
# fallback fire tolerances of the instrumented binary when simulation.yaml has no keys
DEFAULT_FIRE = {"fire_tolerance_rad": 0.01,
                "fire_pitch_tolerance_rad": 0.0,
                "fire_command_jump_rad": 0.08}


def bevy_to_map(vector):
    return BEVY_TO_MAP @ np.asarray(vector, dtype=float)


def wrap_angle(x):
    return (x + math.pi) % (2.0 * math.pi) - math.pi


def solve_ballistic(speed_mps, horizontal_m, height_m):
    """Port of lessons/lesson05_aiming.cpp solve_ballistic (low-drag teaching model).

    Returns the launch elevation theta (rad, positive up) or None if unsolvable; used to
    compare the aim solution implied by the reported target position with the GT one.
    """
    if speed_mps <= 0 or horizontal_m <= 1e-6 or not all(map(math.isfinite,
                                                             (speed_mps, horizontal_m,
                                                              height_m))):
        return None
    a = GRAVITY * (horizontal_m / speed_mps) ** 2 / 2.0
    disc = horizontal_m ** 2 - 4.0 * a * (a + height_m)
    if a <= 0 or disc < 0:
        return None
    root = math.sqrt(disc)
    return math.atan(2.0 * (a + height_m) / (horizontal_m + root))


def percentile(values, q):
    if len(values) == 0:
        return None
    return float(np.percentile(np.asarray(values, dtype=float), q))


def stats(values):
    arr = np.asarray(values, dtype=float)
    if arr.size == 0:
        return {"n": 0}
    return {"n": int(arr.size), "mean": float(arr.mean()), "p50": float(np.median(arr)),
            "p90": float(np.percentile(arr, 90)), "std": float(arr.std())}


def jsonl_rows(path, wanted=None):
    """Yield parsed JSON objects; tolerate a truncated last line and filter by key set."""
    if not path.exists():
        return
    with path.open("r", errors="replace") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                continue
            if wanted is not None and not any(key in row for key in wanted):
                continue
            yield row


def parse_simple_toml(path):
    """Small TOML subset parser good enough for the simulator config."""
    result, section = {}, None
    pattern = re.compile(r"^\s*([A-Za-z0-9_]+)\s*=\s*(.+?)\s*(?:#.*)?$")
    for line in path.read_text(errors="replace").splitlines():
        match = re.match(r"^\s*\[([^\]]+)\]\s*$", line)
        if match:
            section = match.group(1)
            result.setdefault(section, {})
            continue
        match = pattern.match(line)
        if match and section:
            raw = match.group(2)
            if raw.startswith('"') and raw.endswith('"'):
                value = raw[1:-1]
            elif raw in ("true", "false"):
                value = raw == "true"
            else:
                try:
                    value = float(raw)
                except ValueError:
                    value = raw
            result[section][match.group(1)] = value
    return result


def parse_yaml_scalars(path):
    """Extract flat top-level scalar keys from a config yaml (no yaml dependency)."""
    values = {}
    if not path or not Path(path).is_file():
        return values
    pattern = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*):\s*([-+0-9.eE]+)\s*(?:#.*)?$")
    for line in Path(path).read_text(errors="replace").splitlines():
        match = pattern.match(line)
        if match:
            values[match.group(1)] = float(match.group(2))
    return values


# ----------------------------------------------------------------------------------
# run discovery
# ----------------------------------------------------------------------------------
def discover_attempts(run, scenes_filter, attempts_filter, warnings):
    attempts = []
    run_json = run / "run.json"
    if run_json.exists():
        try:
            payload = json.loads(run_json.read_text())
        except json.JSONDecodeError:
            payload = {}
        for entry in payload.get("attempts") or []:
            if "scene" not in entry or "score" not in entry:
                continue
            attempts.append({
                "scene": entry["scene"], "attempt": int(entry["attempt"]),
                "stem": entry.get("stem") or entry["scene"] + "_" + str(entry["attempt"]),
                "start": entry.get("start"), "end": entry.get("end"),
                "score": entry["score"], "status": entry.get("status", "ok"),
                "scores_json": entry.get("scores_json"),
                "panel_png": entry.get("panel_png"),
                "failures": entry.get("failures", []),
                "damage_per_hit": float((entry.get("export") or {}).get("damage_per_hit",
                                                                       10.0)),
            })
    if not attempts:
        # older bench.py runs only left <scene>_<attempt>_timing.json
        for path in sorted(run.glob("*_timing.json")):
            try:
                timing = json.loads(path.read_text())
            except json.JSONDecodeError:
                continue
            scene = timing.get("scene")
            if scene not in SCENES:
                continue
            attempt = int(timing.get("attempt", 1))
            stem = scene + "_" + str(attempt)
            scores_path = run / (stem + "_scores.json")
            try:
                payload = json.loads(scores_path.read_text())
                score = payload["targets"][timing["score_slot"]]
            except (OSError, KeyError, json.JSONDecodeError):
                continue
            attempts.append({"scene": scene, "attempt": attempt, "stem": stem,
                             "start": timing.get("start"), "end": timing.get("end"),
                             "score": score, "status": "ok",
                             "scores_json": str(scores_path), "panel_png": None,
                             "failures": timing.get("failures", {}),
                             "damage_per_hit": float(payload.get("damage_per_hit", 10.0))})
    # keep only the latest accepted record per (scene, attempt)
    dedup = {}
    for entry in attempts:
        key = (entry["scene"], entry["attempt"])
        if key not in dedup or entry["status"] == "ok":
            dedup[key] = entry
    attempts = [entry for entry in dedup.values()
                if (not scenes_filter or entry["scene"] in scenes_filter)
                and (not attempts_filter or entry["attempt"] in attempts_filter)]
    attempts.sort(key=lambda e: (SCENES[e["scene"]], e["attempt"]))
    if not attempts:
        warnings.append("no scored attempts found (run.json attempts / *_timing.json)")
    return attempts


# ----------------------------------------------------------------------------------
# ground truth
# ----------------------------------------------------------------------------------
class GroundTruth:
    def __init__(self, path, warnings):
        self.rows = []
        self.recv = np.empty(0)
        self.armors_name = set()
        self.clock_fit = None
        if not path.exists():
            warnings.append("missing ground truth log: " + str(path))
            return
        for row in jsonl_rows(path, wanted=("tf",)):
            tf = row.get("tf") or {}
            if "odom" not in tf:
                continue
            # gt /tf values are already map-frame (the simulator converts Bevy -> map
            # with x_m=-z_b, y_m=-x_b, z_m=y_b before publishing); do NOT convert again.
            armors = {name: np.asarray(value[:3], dtype=float) for name, value in tf.items()
                      if name.startswith("armor_") and len(value) >= 3}
            self.rows.append({"recv": row["recv"], "stamp": row.get("stamp"),
                              "odom": np.asarray(tf["odom"][:3], dtype=float),
                              "armors": armors})
            self.armors_name.update(armors)
        self.rows.sort(key=lambda row: row["recv"])
        self.recv = np.asarray([row["recv"] for row in self.rows])
        stamped = [row for row in self.rows if row.get("stamp")]
        if len(stamped) > 10:
            self.clock_fit = tuple(float(x) for x in
                                   np.polyfit([row["recv"] for row in stamped],
                                              [row["stamp"] for row in stamped], 1))
        else:
            self.clock_fit = (1.0, 0.0)
        if not self.rows:
            warnings.append("ground truth log has no /tf rows")

    def __len__(self):
        return len(self.rows)

    def nearest_index(self, monotonic, max_step=8):
        if not self.rows:
            return None
        i = int(np.searchsorted(self.recv, monotonic))
        i = min(max(i, 0), len(self.rows) - 1)
        if i > 0 and abs(self.recv[i - 1] - monotonic) < abs(self.recv[i] - monotonic):
            i -= 1
        # some rows miss armor frames: walk a little towards the requested time
        best, best_dt = i, abs(self.recv[i] - monotonic)
        for step in range(1, max_step + 1):
            for j in (i - step, i + step):
                if 0 <= j < len(self.rows):
                    dt = abs(self.recv[j] - monotonic)
                    if dt < best_dt:
                        best, best_dt = j, dt
        return best

    def at(self, monotonic):
        i = self.nearest_index(monotonic)
        if i is None:
            return None
        return self.rows[i]

    def rows_between(self, start, end):
        lo = int(np.searchsorted(self.recv, start))
        hi = int(np.searchsorted(self.recv, end))
        return self.rows[lo:hi]


def detect_target_boards(gt, car_center, start, end, min_fraction=0.6):
    """Armor frames that stay within 0.6 m of the active target car center in the window."""
    rows = gt.rows_between(start, end)
    if not rows:
        return []
    counts = Counter()
    for row in rows:
        for name, position in row["armors"].items():
            if float(np.linalg.norm(position - car_center)) < 0.6:
                counts[name] += 1
    boards = [name for name, count in counts.items() if count >= min_fraction * len(rows)]
    if not boards and counts:
        boards = [max(counts, key=counts.get)]
    return sorted(boards)


# ----------------------------------------------------------------------------------
# per-attempt metrics
# ----------------------------------------------------------------------------------
def coverage_metrics(aim_rows):
    total = len(aim_rows)
    if total == 0:
        return {"frames": 0}

    def count(field):
        return sum(1 for row in aim_rows if row.get(field))

    phases = Counter(row.get("phase", "?") for row in aim_rows)
    diagnostics = Counter(row.get("diagnostic", "") for row in aim_rows if row.get("diagnostic"))
    detections = Counter(min(int(row.get("detections", 0)), 3) for row in aim_rows)
    processing = [row["processing_ms"] for row in aim_rows if "processing_ms" in row]
    age = [row["age_ms"] for row in aim_rows if "age_ms" in row]
    reacquired = sum(1 for row in aim_rows if row.get("reacquired"))
    reacquire_diagnostic = sum(1 for row in aim_rows
                               if str(row.get("diagnostic", "")).startswith("reacquire"))
    transitions = Counter()
    previous = None
    temp_lost_episodes, temp_lost_duration, temp_start = 0, [], None
    for row in aim_rows:
        phase = row.get("phase", "?")
        if previous is not None and phase != previous:
            transitions[previous + "->" + phase] += 1
            if phase == "TEMP_LOST":
                temp_lost_episodes += 1
                temp_start = row.get("capture_t")
            elif previous == "TEMP_LOST" and temp_start is not None:
                temp_lost_duration.append(row.get("capture_t", temp_start) - temp_start)
        previous = phase
    positions = [row["position"] for row in aim_rows if row.get("position")]
    unique_positions = len({tuple(round(float(x), 3) for x in point) for point in positions})
    command_yaws = [round(float(row.get("yaw", 0.0)), 5) for row in aim_rows
                    if row.get("control")]
    unique_commands = len(set(command_yaws))
    return {
        "frames": total,
        "target_position_frames": len(positions),
        "target_position_unique": unique_positions,
        "target_position_span_m": (max((max(abs(point[i] - positions[0][i])
                                           for point in positions) for i in range(3)),
                                      default=0.0) if positions else 0.0),
        "command_frames": len(command_yaws),
        "command_unique": unique_commands,
        "control": count("control"),
        "observed": count("observed"),
        "shoot_request": count("shoot_request"),
        "velocity_valid": count("velocity_valid"),
        "reacquired": reacquired,
        "reacquire_diagnostic": reacquire_diagnostic,
        "control_percent": 100.0 * count("control") / total,
        "observed_percent": 100.0 * count("observed") / total,
        "shoot_request_percent": 100.0 * count("shoot_request") / total,
        "phase_counts": dict(phases),
        "phase_percent": {name: 100.0 * value / total for name, value in phases.items()},
        "diagnostic_counts": dict(diagnostics.most_common(20)),
        "diagnostic_percent": {name: 100.0 * value / total
                               for name, value in diagnostics.most_common(20)},
        "detections_hist": {str(key): detections.get(key, 0) for key in range(4)},
        "detections_mean": float(np.mean([row.get("detections", 0) for row in aim_rows])),
        "processing_ms": stats(processing),
        "age_ms": stats(age),
        "phase_transitions": dict(transitions.most_common(12)),
        "temp_lost_episodes": temp_lost_episodes,
        "temp_lost_mean_s": (float(np.mean(temp_lost_duration)) if temp_lost_duration else None),
    }


def infer_settled_tolerances(io_rows, fire_config, warnings):
    """The frozen baseline binary may lack fire_* keys in yaml; recover its effective
    tolerances by matching the logged settled flag on candidate tolerance sets."""
    if fire_config.get("source") == "simulation.yaml":
        return dict(fire_config)
    # The exact gimbal_settled implementation of the frozen binary is not observable from
    # the logs, so fit both the rule shape and the tolerances against the settled column.
    candidates = []
    for model in ("measured", "command_jump", "measured_and_jump", "measured_prev"):
        for yaw_tol in (0.01, 0.012, 0.016, 0.02, 0.03, 0.05):
            for pitch_tol in (0.0, 0.006, 0.007, 0.01, 0.02, 0.05):
                for jump in (0.005, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06, 0.08, 0.1, 0.2):
                    candidates.append({"model": model,
                                       "fire_tolerance_rad": yaw_tol,
                                       "fire_pitch_tolerance_rad": pitch_tol,
                                       "fire_command_jump_rad": jump})
    sample = [row for row in io_rows if row.get("prev")][:2000]
    best = None
    for candidate in candidates:
        effective_pitch = candidate["fire_pitch_tolerance_rad"] or candidate["fire_tolerance_rad"]
        agree = 0
        for row in sample:
            measured = (abs(wrap_angle(row.get("myaw", 0.0) - row.get("cmd_yaw", 0.0)))
                        <= candidate["fire_tolerance_rad"] and
                        abs(wrap_angle(row.get("mpitch", 0.0) - row.get("cmd_pitch", 0.0)))
                        <= effective_pitch)
            measured_prev = (abs(wrap_angle(row.get("myaw", 0.0) - row.get("prev_yaw", 0.0)))
                             <= candidate["fire_tolerance_rad"] and
                             abs(wrap_angle(row.get("mpitch", 0.0) -
                                            row.get("prev_pitch", 0.0)))
                             <= effective_pitch)
            jump = (abs(wrap_angle(row.get("cmd_yaw", 0.0) - row.get("prev_yaw", 0.0)))
                    <= candidate["fire_command_jump_rad"] and
                    abs(row.get("cmd_pitch", 0.0) - row.get("prev_pitch", 0.0))
                    <= candidate["fire_command_jump_rad"])
            if candidate["model"] == "measured":
                settled = measured
            elif candidate["model"] == "measured_prev":
                settled = measured_prev
            elif candidate["model"] == "command_jump":
                settled = jump
            else:
                settled = measured and jump
            settle_flag = bool(row.get("prev")) and bool(settled)
            agree += int(settle_flag == bool(row.get("settled")))
        agreement = agree / max(1, len(sample))
        if best is None or agreement > best[0]:
            best = (agreement, candidate)
    result = dict(best[1])
    result["source"] = "inferred from io.jsonl"
    result["agreement"] = round(best[0], 4)
    if best[0] < 0.97:
        warnings.append("could not fully reproduce settled flag (agreement "
                        + format(best[0], ".3f")
                        + "); fire gate breakdown is approximate")
    return result


def io_gate_metrics(io_rows, fire_config, warnings):
    if not io_rows:
        return {"write_frames": 0}
    write = len(io_rows)
    cmd_control = sum(1 for row in io_rows if row.get("cmd_control"))
    cmd_shoot = sum(1 for row in io_rows if row.get("cmd_shoot"))
    can_control = sum(1 for row in io_rows if row.get("can_control"))
    can_fire = sum(1 for row in io_rows if row.get("can_fire"))
    deny = Counter()
    for row in io_rows:
        if row.get("cmd_control") and not row.get("can_control"):
            if not row.get("valid_input"):
                deny["invalid_input"] += 1
            elif not row.get("auto_aim"):
                deny["not_auto_aim"] += 1
            elif not row.get("feedback_fresh"):
                deny["feedback_stale"] += 1
            elif not row.get("allow_fire"):
                deny["allow_fire_off"] += 1
            else:
                deny["other_control_reject"] += 1
        if row.get("cmd_control") and row.get("can_control") and row.get("cmd_shoot") and \
                not row.get("can_fire"):
            if not row.get("allow_fire"):
                deny["fire_disabled"] += 1
            elif not row.get("prev"):
                deny["no_previous_command"] += 1
            elif not row.get("settled"):
                deny["unsettled"] += 1
            else:
                deny["other_fire_reject"] += 1
    tolerances = infer_settled_tolerances(io_rows, fire_config, warnings)
    sub = Counter()
    for row in io_rows:
        if not (row.get("cmd_control") and row.get("can_control") and row.get("cmd_shoot")):
            continue
        if row.get("can_fire") or not row.get("prev") or row.get("settled"):
            continue
        yaw_tol = tolerances["fire_tolerance_rad"]
        pitch_tol = tolerances["fire_pitch_tolerance_rad"] or yaw_tol
        jump_tol = tolerances["fire_command_jump_rad"]
        model = tolerances.get("model", "measured_and_jump")
        before = sum(sub.values())
        if model in ("measured", "measured_and_jump"):
            if abs(wrap_angle(row.get("myaw", 0.0) - row.get("cmd_yaw", 0.0))) > yaw_tol:
                sub["measured_yaw_lag"] += 1
            if abs(wrap_angle(row.get("mpitch", 0.0) - row.get("cmd_pitch", 0.0))) > pitch_tol:
                sub["measured_pitch_lag"] += 1
        if model in ("command_jump", "measured_and_jump"):
            if "prev_yaw" in row and abs(wrap_angle(row.get("cmd_yaw", 0.0) -
                                                    row.get("prev_yaw", 0.0))) > jump_tol:
                sub["command_yaw_jump"] += 1
            if "prev_pitch" in row and abs(row.get("cmd_pitch", 0.0) -
                                           row.get("prev_pitch", 0.0)) > jump_tol:
                sub["command_pitch_jump"] += 1
        if sum(sub.values()) == before:
            sub["unexplained"] += 1
    return {
        "write_frames": write,
        "cmd_control": cmd_control, "cmd_control_percent": 100.0 * cmd_control / write,
        "cmd_shoot": cmd_shoot, "cmd_shoot_percent": 100.0 * cmd_shoot / write,
        "can_control": can_control, "can_control_percent": 100.0 * can_control / write,
        "can_fire": can_fire, "can_fire_percent": 100.0 * can_fire / write,
        "denied": dict(deny),
        "settled_sub_reasons": dict(sub),
        "settled_tolerances": tolerances,
    }


def gt_aim_metrics(aim_rows, gt, boards, offsets):
    """Compare observed aim target positions / commands with GT board centers."""
    pairs = []
    for row in aim_rows:
        if not row.get("position") or not row.get("observed"):
            continue
        truth = gt.at(row.get("capture_t"))
        if truth is None:
            continue
        vectors = [truth["armors"][name] - truth["odom"] for name in boards
                   if name in truth["armors"]]
        if not vectors:
            continue
        aim = np.asarray(row["position"], dtype=float)
        pairs.append((row, vectors[int(np.argmin([float(np.linalg.norm(aim - vector))
                                                  for vector in vectors]))]))
    if not pairs:
        return {"n": 0}
    residual = np.asarray([row["position"] for row, _ in pairs], dtype=float) - \
        np.asarray([vector for _, vector in pairs], dtype=float)
    bias = np.median(residual, axis=0)
    corrected = residual - bias
    norms = np.linalg.norm(residual, axis=1)
    corrected_norms = np.linalg.norm(corrected, axis=1)
    yaw_errors, pitch_errors = [], []
    speed = max(0.1, offsets["bullet_speed"])
    for row, vector in pairs:
        if not row.get("control"):
            continue
        horizontal = max(1e-6, math.hypot(vector[0], vector[1]))
        yaw_gt = math.atan2(vector[1], vector[0])
        required = solve_ballistic(speed, horizontal, float(vector[2]))
        aim = row["position"]
        estimated = solve_ballistic(speed, max(1e-6, math.hypot(aim[0], aim[1])),
                                    float(aim[2]))
        yaw_errors.append(wrap_angle((row.get("yaw", 0.0) + offsets["yaw_convention"]) - yaw_gt))
        if required is not None and estimated is not None:
            # positive = the command asks for a higher muzzle elevation than required,
            # i.e. the shot flies high; negative = the shot flies low (undershoot)
            pitch_errors.append(estimated - required)
    return {
        "n": len(pairs),
        "bias_m": [float(x) for x in bias],
        "bias_norm_m": float(np.linalg.norm(bias)),
        "residual_norm_p50_m": percentile(norms, 50),
        "residual_norm_p90_m": percentile(norms, 90),
        "corrected_norm_p50_m": percentile(corrected_norms, 50),
        "corrected_norm_p90_m": percentile(corrected_norms, 90),
        "corrected_std_m": [float(x) for x in corrected.std(axis=0)],
        "yaw_error": {"median_deg": math.degrees(float(np.median(yaw_errors)))
                      if yaw_errors else None,
                      "p90_abs_deg": math.degrees(percentile([abs(v) for v in yaw_errors], 90))
                      if yaw_errors else None,
                      "std_deg": math.degrees(float(np.std(yaw_errors)))
                      if yaw_errors else None},
        "pitch_error": {"median_deg": math.degrees(float(np.median(pitch_errors)))
                        if pitch_errors else None,
                        "p90_abs_deg": math.degrees(percentile([abs(v) for v in pitch_errors], 90))
                        if pitch_errors else None,
                        "std_deg": math.degrees(float(np.std(pitch_errors)))
                        if pitch_errors else None},
        "calibration": {key: float(value) for key, value in offsets.items()
                        if key in ("yaw_convention", "pitch_convention", "muzzle_z")},
    }


def aim_at(captures, rows, monotonic):
    if not captures:
        return None
    i = bisect.bisect_left(captures, monotonic)
    i = min(max(i, 0), len(rows) - 1)
    if i > 0 and abs(captures[i - 1] - monotonic) < abs(captures[i] - monotonic):
        i -= 1
    return rows[i]


def fit_angle_conventions(launches, aim_captures, aim_rows, offsets):
    """Fit the launch-mount yaw/pitch convention offsets from launch records.

    The hit launch velocity is the initial muzzle velocity; its map-frame heading and
    elevation are the true gun direction.  Comparing with the newest control command
    gives the constant yaw/pitch offsets of the teaching simulator's mounted launcher.
    """
    yaw_samples, pitch_samples, muzzle_z = [], [], []
    for launch in launches:
        if not launch.get("velocity"):
            continue
        mono = launch["t"] + offsets["mono_at_sim_zero"]
        command = aim_at(aim_captures, aim_rows, mono)
        if command is None or not command.get("control"):
            continue
        velocity = bevy_to_map(launch["velocity"])
        norm = float(np.linalg.norm(velocity))
        if norm <= 0:
            continue
        yaw_samples.append(math.atan2(velocity[1], velocity[0]) - command.get("yaw", 0.0))
        pitch_samples.append(command.get("pitch", 0.0) -
                             math.asin(float(np.clip(velocity[2] / norm, -1, 1))))
        if launch.get("origin"):
            muzzle_z.append(bevy_to_map(launch["origin"])[2])
    if yaw_samples:
        offsets["yaw_convention"] = float(np.median(yaw_samples))
        offsets["yaw_convention_std_deg"] = math.degrees(float(np.std(yaw_samples)))
        offsets["pitch_convention"] = float(np.median(pitch_samples))
        offsets["pitch_convention_std_deg"] = math.degrees(float(np.std(pitch_samples)))
        if abs(offsets["pitch_convention"]) > 1.2:
            offsets["pitch_convention"] = 0.0
    if muzzle_z:
        offsets["muzzle_z"] = float(np.median(muzzle_z)) - 11.0 * 0.0
    return offsets


def ballistics_metrics(launches, segments, impacts, gt, boards, start, end, offsets):
    """Classify every shot inside the window and measure its trajectory vs GT armors."""
    zero = offsets["mono_at_sim_zero"]
    shot_ids = [launch["shot_id"] for launch in launches if start <= launch["t"] + zero <= end]
    if not shot_ids:
        return {"launches": 0}
    shot_set = set(shot_ids)
    by_segment = defaultdict(list)
    for segment in segments:
        if segment["shot_id"] in shot_set and segment.get("start") is not None:
            by_segment[segment["shot_id"]].append(segment)
    impact_by_shot = {impact["shot_id"]: impact for impact in impacts
                      if impact["shot_id"] in shot_set}

    def board_vectors(monotonic):
        """Absolute map-frame armor CENTER positions (impact points are absolute)."""
        truth = gt.at(monotonic)
        if truth is None:
            return []
        return [truth["armors"][name] for name in boards if name in truth["armors"]]

    # 1) impact offset: impact point vs nearest GT board center for real Armor hits
    offset_samples = []
    for impact in impact_by_shot.values():
        if impact.get("kind") != "Armor" or impact.get("shadow"):
            continue
        vectors = board_vectors(impact["t"] + zero)
        if not vectors:
            continue
        point = bevy_to_map(impact["point"])
        distances = [float(np.linalg.norm(point - vector)) for vector in vectors]
        index = int(np.argmin(distances))
        if distances[index] <= 0.5:  # only real on-target hits define the impact offset
            offset_samples.append(point - vectors[index])
    impact_offset = np.median(np.asarray(offset_samples), axis=0) \
        if offset_samples else np.zeros(3)

    # 2) per-shot trajectory minimum distance to the GT board center (bias corrected)
    shots = []
    armor_hit_distances = []
    for shot_id in sorted(shot_ids):
        samples = []
        for segment in by_segment.get(shot_id, []):
            samples.append((segment["t"] + zero, segment["start"]))
            samples.append((segment["t"] + segment.get("dt", 0.0) + zero, segment["end"]))
        impact = impact_by_shot.get(shot_id)
        if impact is not None:
            samples.append((impact["t"] + zero, impact["point"]))
        best_raw, best_corrected = None, None
        for sample_mono, point in samples:
            vectors = board_vectors(sample_mono)
            if not vectors:
                continue
            mapped = bevy_to_map(point)
            raw = min(float(np.linalg.norm(mapped - vector)) for vector in vectors)
            corrected = min(float(np.linalg.norm(mapped - vector - impact_offset))
                            for vector in vectors)
            if best_raw is None or raw < best_raw:
                best_raw = raw
            if best_corrected is None or corrected < best_corrected:
                best_corrected = corrected
        kind = impact.get("kind", "Unresolved") if impact is not None else "Unresolved"
        if impact is not None and impact.get("shadow"):
            kind = "Shadow"
        shots.append({"shot_id": int(shot_id), "kind": kind,
                      "min_dist_cm": None if best_raw is None else round(100.0 * best_raw, 2),
                      "corrected_min_cm": None if best_corrected is None else
                      round(100.0 * best_corrected, 2)})
        if kind == "Armor" and best_corrected is not None:
            armor_hit_distances.append(best_corrected)
    # 3) hit-zone radius from real hits (bias corrected), then miss classes
    hit_zone = float(np.percentile(armor_hit_distances, 90)) if armor_hit_distances else 0.05
    kinds = Counter(shot["kind"] for shot in shots)
    misses = [shot for shot in shots if shot["kind"] not in ("Armor", "Shadow")
              and shot["corrected_min_cm"] is not None]
    classification = Counter()
    for shot in misses:
        corrected = shot["corrected_min_cm"]
        if corrected is None:
            classification["unknown"] += 1
        elif corrected / 100.0 < 0.04:
            classification["near_lt4cm"] += 1
        elif corrected / 100.0 <= 0.08:
            classification["edge_4_8cm"] += 1
        else:
            classification["far_gt8cm"] += 1
    convertible = Counter()
    for shot in misses:
        if shot["corrected_min_cm"] is not None and shot["corrected_min_cm"] / 100.0 <= hit_zone:
            convertible[shot["kind"]] += 1
    raw_classification = Counter()
    for shot in misses:
        raw = shot["min_dist_cm"]
        if raw is None:
            continue
        if raw / 100.0 < 0.04:
            raw_classification["near_lt4cm"] += 1
        elif raw / 100.0 <= 0.08:
            raw_classification["edge_4_8cm"] += 1
        else:
            raw_classification["far_gt8cm"] += 1
    upper = kinds.get("Armor", 0) + int(sum(convertible.values()))
    return {
        "launches": len(shot_ids),
        "kinds": dict(kinds),
        "miss_classes_bias_corrected": dict(classification),
        "miss_classes_raw": dict(raw_classification),
        "impact_offset_m": [round(float(x), 4) for x in impact_offset],
        "impact_offset_norm_cm": round(100.0 * float(np.linalg.norm(impact_offset)), 2),
        "hit_zone_radius_cm": round(100.0 * hit_zone, 2),
        "armor_hit_min_dist_p50_cm": round(100.0 * percentile(armor_hit_distances, 50), 2)
        if armor_hit_distances else None,
        "armor_hit_min_dist_p90_cm": round(100.0 * percentile(armor_hit_distances, 90), 2)
        if armor_hit_distances else None,
        "convertible_by_kind": dict(convertible),
        "convertible_total": int(sum(convertible.values())),
        "convertible_qf": int(convertible.get("QueryFailure", 0)),
        "upper_bound_hits": int(upper),
        "note": "QueryFailure is counted as a potential hit only as an inference: the swept "
                "trajectory stops as close to the armor as real hits do.",
        "shots": shots,
    }


def overwritten_metrics(timing_rows):
    if not timing_rows:
        return {"frames": 0}
    values = [row.get("overwritten", 0) for row in timing_rows]
    processed = sum(1 for row in timing_rows if row.get("result_age_ms", -1) >= 0)
    return {"frames": len(timing_rows), "processed": processed,
            "overwritten": int(max(values) - min(values)) if values else 0,
            "overwritten_final": int(max(values)) if values else 0,
            "result_age_ms": stats([row["result_age_ms"] for row in timing_rows
                                    if row.get("result_age_ms", -1) >= 0]),
            "capture_age_ms": stats([row["capture_age_ms"] for row in timing_rows
                                     if row.get("capture_age_ms", -1) >= 0])}


# ----------------------------------------------------------------------------------
# timebase
# ----------------------------------------------------------------------------------
def estimate_timebase(gt, hits_path, attempts, warnings):
    offsets = {"mono_at_sim_zero": None, "source": "none", "pitch_convention": 0.0,
               "yaw_convention": 0.0, "muzzle_z": 0.06, "bullet_speed": 25.0}
    last_diag = None
    launches, segments, impacts = [], [], []
    if hits_path.exists():
        for row in jsonl_rows(hits_path):
            event = row.get("event")
            if event == "diagnostics":
                last_diag = row
            elif event == "launch":
                launches.append(row)
            elif event == "segment":
                segments.append(row)
            elif event == "impact":
                impacts.append(row)
    if gt.clock_fit is None or not gt.rows:
        warnings.append("no gt clock fit; ballistics GT association unavailable")
        return None, launches, segments, impacts
    slope, intercept = gt.clock_fit
    if last_diag is None:
        warnings.append("cannot estimate simulator-clock offset (missing hits diagnostics)")
        return offsets, launches, segments, impacts
    epoch_offset = gt.rows[-1]["stamp"] - last_diag["t"]
    mono0 = (epoch_offset - intercept) / slope
    offsets["mono_at_sim_zero"] = float(mono0)
    offsets["source"] = "last_tf_stamp-last_diag"
    # refinement impacts must fall inside a scored window: pre-selection shots aim at the
    # other (parked) target cars and would only add a large constant distance
    windows = [(attempt["start"], attempt["end"]) for attempt in attempts
               if attempt.get("start") is not None]
    # Refinement needs impacts on a MOVING target: a static target does not constrain the
    # time offset at all, so a static-only run must keep the coarse estimate.  Impacts from
    # a scene whose aim log never produced armor hits (all Environment/Body) are useless too.
    moving_scenes = {"translation", "rotation"}
    moving_windows = [(attempt["start"], attempt["end"]) for attempt in attempts
                      if attempt.get("start") is not None
                      and attempt["scene"] in moving_scenes]
    armor_impacts = [impact for impact in impacts
                     if impact.get("kind") == "Armor" and not impact.get("shadow")
                     and any(start - 0.5 <= impact["t"] + mono0 <= end + 0.5
                             for start, end in windows)]
    moving_armor_impacts = [impact for impact in armor_impacts
                            if any(start - 0.5 <= impact["t"] + mono0 <= end + 0.5
                                   for start, end in moving_windows)]
    boards = sorted({name for attempt in attempts for name in attempt.get("boards") or []})
    if moving_armor_impacts and boards:
        best = None
        for delta in np.arange(-0.6, 0.6001, 0.002):
            total, count = 0.0, 0
            for impact in moving_armor_impacts:
                truth = gt.at(impact["t"] + mono0 + float(delta))
                if truth is None:
                    continue
                point = bevy_to_map(impact["point"])
                # impact points are absolute map coordinates: compare with the absolute
                # armor CENTER, not with the gimbal-relative aim vector
                distances = [float(np.linalg.norm(point - truth["armors"][name]))
                             for name in boards if name in truth["armors"]]
                if distances:
                    total += min(distances)
                    count += 1
            if count and (best is None or total / count < best[1]):
                best = (float(delta), total / count, count)
        if best is not None and abs(best[0]) >= 0.598:
            # minimum on the search boundary: the coarse estimate is more trustworthy
            best = None
            warnings.append("simulator-clock refinement hit the search boundary; "
                            "keeping the coarse offset estimate")
        if best is not None:
            offsets["mono_at_sim_zero"] = float(mono0 + best[0])
            offsets["source"] = "armor_impact_minimisation"
            offsets["refine_delta_s"] = round(best[0], 4)
            offsets["refine_mean_dist_cm"] = round(100.0 * best[1], 2)
            offsets["refine_samples"] = best[2]
            if best[1] > 0.15:
                warnings.append("simulator-clock refinement residual is large ("
                                + format(100.0 * best[1], ".1f") + " cm); GT join may be off")
    else:
        offsets["source"] = "last_tf_stamp-last_diag (unrefined)"
        warnings.append("no Armor impacts on a moving target; simulator-clock offset kept at "
                        "the coarse estimate - per-shot GT distance analysis is unreliable, "
                        "terminal-impact kinds remain valid")
    return offsets, launches, segments, impacts


# ----------------------------------------------------------------------------------
# main analysis
# ----------------------------------------------------------------------------------
def analyze(args):
    run_arg = args.run
    if isinstance(run_arg, (list, tuple)):
        run_arg = run_arg[0]
    run = Path(run_arg).resolve()
    warnings = []
    if not run.is_dir():
        raise SystemExit("run directory not found: " + str(run))
    scenes_filter = [s.strip() for s in args.scene.split(",") if s.strip()] if args.scene else []
    attempts_filter = [int(x) for x in args.attempt.split(",") if x.strip()] if args.attempt else []
    attempts = discover_attempts(run, scenes_filter, attempts_filter, warnings)

    config = {}
    if (run / "config.toml").exists():
        try:
            config = parse_simple_toml(run / "config.toml")
        except Exception as error:  # noqa: BLE001
            warnings.append("cannot parse config.toml: " + str(error))
    training = config.get("training", {})
    targets_x = float(training.get("targets_x", -8.0))
    targets_y = float(training.get("targets_y", 0.0))
    car_center = np.array([0.0, -targets_x, targets_y])
    distance = abs(targets_x + 11.0)

    yaml_values = parse_yaml_scalars(run / "simulation.yaml")
    fire_config = {key: yaml_values.get(key, value) for key, value in DEFAULT_FIRE.items()}
    fire_config["source"] = "simulation.yaml" if all(key in yaml_values for key in DEFAULT_FIRE) \
        else "binary defaults (no yaml keys)"

    provenance = {}
    if (run / "provenance.json").exists():
        try:
            provenance = json.loads((run / "provenance.json").read_text())
        except json.JSONDecodeError:
            warnings.append("cannot parse provenance.json")

    gt = GroundTruth(run / "gt.jsonl", warnings)
    aim_rows = list(jsonl_rows(run / "aim.jsonl", wanted=("phase",)))
    aim_rows.sort(key=lambda row: row.get("capture_t", 0.0))
    aim_captures = [row.get("capture_t", 0.0) for row in aim_rows]
    io_rows = list(jsonl_rows(run / "io.jsonl", wanted=("can_fire",)))
    io_rows.sort(key=lambda row: row.get("t", 0.0))
    timing_rows = list(jsonl_rows(run / "timing.jsonl", wanted=("overwritten",)))
    timing_rows.sort(key=lambda row: row.get("t", 0.0))

    for attempt in attempts:
        if attempt.get("start") is None:
            attempt["boards"] = []
            continue
        attempt["boards"] = detect_target_boards(gt, car_center, attempt["start"],
                                                 attempt["end"])
    timebase, launches, segments, impacts = estimate_timebase(gt, run / "hits.jsonl",
                                                             attempts, warnings)
    if launches:
        speeds = [float(np.linalg.norm(launch.get("velocity", [0, 0, 0])))
                  for launch in launches if launch.get("velocity")]
        if speeds:
            timebase["bullet_speed"] = float(np.median(speeds))
    offsets = timebase or {"mono_at_sim_zero": None, "pitch_convention": 0.0,
                           "yaw_convention": 0.0, "muzzle_z": 0.06, "bullet_speed": 25.0}

    if timebase is not None and timebase.get("mono_at_sim_zero") is not None:
        offsets = fit_angle_conventions(launches, aim_captures, aim_rows, offsets)

    results = []
    for attempt in attempts:
        start, end = attempt.get("start"), attempt.get("end")
        entry = {"scene": attempt["scene"], "attempt": attempt["attempt"],
                 "stem": attempt["stem"], "status": attempt.get("status", "ok"),
                 "start": start, "end": end,
                 "wall_seconds": None if start is None else end - start,
                 "boards": attempt["boards"],
                 "score": attempt["score"],
                 "panel_png": attempt.get("panel_png"),
                 "scores_json": attempt.get("scores_json"),
                 "failures": attempt.get("failures", [])}
        if start is None or not timebase or timebase.get("mono_at_sim_zero") is None:
            entry["note"] = "attempt window / clock alignment unavailable"
            results.append(entry)
            continue
        zero = timebase["mono_at_sim_zero"]
        window_aim = [row for row in aim_rows if start <= row.get("capture_t", 0.0) <= end]
        window_io = [row for row in io_rows if start <= row.get("t", 0.0) <= end]
        window_timing = [row for row in timing_rows if start <= row.get("t", 0.0) <= end]
        window_launches = [launch for launch in launches if start <= launch["t"] + zero <= end]
        entry["coverage"] = coverage_metrics(window_aim)
        frozen = []
        coverage = entry["coverage"]
        # only moving-target scenes can be "frozen": a genuinely static armor keeps a
        # constant PnP position and constant command by design
        if attempt["scene"] in ("translation", "rotation") and \
                coverage.get("target_position_frames", 0) >= 50 and \
                coverage.get("target_position_unique", 0) < max(
                    5, 0.05 * coverage["target_position_frames"]):
            frozen.append("target position nearly constant ("
                          + str(coverage["target_position_unique"]) + "/"
                          + str(coverage["target_position_frames"]) + " unique)")
        if attempt["scene"] in ("translation", "rotation") and \
                coverage.get("command_frames", 0) >= 50 and \
                coverage.get("command_unique", 0) < max(5, 0.05 * coverage["command_frames"]):
            frozen.append("gimbal command nearly constant ("
                          + str(coverage["command_unique"]) + "/"
                          + str(coverage["command_frames"]) + " unique)")
        if frozen:
            entry["frozen_output"] = frozen
            warnings.append("attempt " + attempt["stem"] + ": " + "; ".join(frozen)
                            + " - tracking/command output is not updating, scores are invalid "
                              "for accuracy/aim-error conclusions")
        entry["io"] = io_gate_metrics(window_io, fire_config, warnings)
        entry["overwritten"] = overwritten_metrics(window_timing)
        entry["launches_actual"] = len(window_launches)
        entry["shots_from_score"] = attempt["score"].get("shots")
        entry["gt_aim"] = gt_aim_metrics(window_aim, gt, attempt["boards"], offsets) \
            if len(gt) else {"n": 0}
        entry["ballistics"] = ballistics_metrics(window_launches, segments, impacts, gt,
                                                 attempt["boards"], start, end, offsets) \
            if len(gt) else {"launches": len(window_launches)}
        # shots / hit-rate / convertible upper-bound metrics (lead's A/B accounting)
        score = attempt["score"]
        test_seconds = score.get("test_seconds") or (end - start)
        damage = attempt.get("damage_per_hit", 10.0)
        ball = entry["ballistics"] or {}
        convertible = ball.get("convertible_by_kind") or {}
        qf_convertible = int(convertible.get("QueryFailure", 0))
        body_convertible = int(convertible.get("Body", 0))
        env_convertible = int(convertible.get("Environment", 0))
        hits = int(score.get("hits", 0))
        shots = int(score.get("shots", 0))
        entry["launches_per_second"] = (entry["launches_actual"] / test_seconds
                                        if test_seconds else None)
        entry["hit_rate_percent"] = 100.0 * hits / shots if shots else None
        entry["hit_rate_incl_qf_percent"] = (100.0 * (hits + qf_convertible) / shots
                                             if shots else None)
        entry["convertible"] = {"qf": qf_convertible, "body": body_convertible,
                                "environment": env_convertible,
                                "total": qf_convertible + body_convertible + env_convertible}
        entry["upper_bound_dps"] = ((hits + qf_convertible + body_convertible) * damage
                                    / test_seconds) if test_seconds else None
        entry["upper_bound_hits"] = hits + qf_convertible + body_convertible
        if entry["shots_from_score"] is not None and entry["launches_actual"] and \
                abs(entry["launches_actual"] - entry["shots_from_score"]) > 3:
            entry.setdefault("notes", []).append(
                "launch events (" + str(entry["launches_actual"])
                + ") differ from scored shots (" + str(entry["shots_from_score"]) + ") by >3")
        results.append(entry)

    aggregate = {}
    for scene in sorted({entry["scene"] for entry in results}, key=lambda s: SCENES[s]):
        rows = [entry for entry in results if entry["scene"] == scene
                and entry["status"] == "ok"]
        if not rows:
            continue
        dps = [entry["score"]["dps"] for entry in rows]
        accuracy = [entry["score"]["accuracy_percent"] for entry in rows]
        aggregate[scene] = {
            "attempts": len(rows),
            "dps_best": max(dps), "dps_mean": float(np.mean(dps)),
            "dps_std": float(np.std(dps)),
            "accuracy_best": max(accuracy), "accuracy_mean": float(np.mean(accuracy)),
            "accuracy_std": float(np.std(accuracy)),
            "hits_total": int(sum(entry["score"]["hits"] for entry in rows)),
            "shots_total": int(sum(entry["score"]["shots"] for entry in rows)),
            "off_target_total": int(sum(entry["score"].get("off_target", 0)
                                        for entry in rows)),
            "upper_bound_dps_best": max(entry.get("upper_bound_dps") or 0.0
                                        for entry in rows),
            "upper_bound_dps_mean": float(np.mean([entry.get("upper_bound_dps") or 0.0
                                                   for entry in rows])),
            "hit_rate_incl_qf_mean": float(np.mean([entry.get("hit_rate_incl_qf_percent")
                                                    or 0.0 for entry in rows])),
            "control_percent_mean": float(np.mean([(entry.get("coverage") or {}).get(
                "control_percent", 0.0) for entry in rows])),
            "reacquired_total": int(sum((entry.get("coverage") or {}).get("reacquired", 0)
                                        for entry in rows)),
        }

    summary = {
        "run": {
            "out": str(run),
            "argv": provenance.get("argv") or [],
            "provenance": provenance,
            "scenes": sorted({entry["scene"] for entry in results}, key=lambda s: SCENES[s]),
            "attempts_per_scene": max((entry["attempt"] for entry in results), default=0),
            "targets_x_m": targets_x,
            "target_distance_m": round(distance, 3),
            "detector": provenance.get("detector") or "opencv",
            "seconds_per_window": provenance.get("seconds"),
            "config": {"training": training},
        },
        "timebase": timebase,
        "calibration": {key: value for key, value in offsets.items()
                        if key in ("yaw_convention", "pitch_convention",
                                   "yaw_convention_std_deg", "pitch_convention_std_deg",
                                   "muzzle_z", "bullet_speed")},
        "fire_config": fire_config,
        "attempts": results,
        "aggregate": aggregate,
        "warnings": warnings,
    }
    out_dir = Path(args.out).resolve() if args.out else run
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False))
    if not args.json_only:
        (out_dir / "summary.md").write_text(render_markdown(summary, run), encoding="utf-8")
    return summary, out_dir


# ----------------------------------------------------------------------------------
# markdown
# ----------------------------------------------------------------------------------
def fmt(value, digits=2, suffix=""):
    if value is None:
        return "-"
    if isinstance(value, float):
        if not math.isfinite(value):
            return "-"
        return format(value, "." + str(digits) + "f") + suffix
    return str(value) + suffix


def render_markdown(summary, run):
    lines = []
    meta = summary["run"]
    lines.append("# 闭环运行分析：" + str(run.name))
    lines.append("")
    lines.append("- 运行目录：" + str(run))
    argv = meta.get("argv") or []
    lines.append("- 命令：" + " ".join(str(x) for x in argv))
    lines.append("- 靶距：" + str(meta["target_distance_m"]) + " m（targets_x="
                 + str(meta["targets_x_m"]) + " m，观察者 x=-11 m），检测后端："
                 + str(meta.get("detector")) + "，每窗口 "
                 + str(meta.get("seconds_per_window")) + " s")
    provenance = meta.get("provenance") or {}
    hashes = provenance.get("inputs_sha256") or {}
    interesting = {Path(key).name: value[:12] for key, value in hashes.items()
                   if Path(key).name in ("training", "lesson05_tracking.yaml")}
    lines.append("- 构建/tracking sha256：" + json.dumps(interesting, ensure_ascii=False))
    timebase = summary.get("timebase") or {}
    if timebase.get("mono_at_sim_zero") is not None:
        lines.append("- 仿真时钟对齐：CLOCK_MONOTONIC(t=0) ≈ "
                     + format(timebase["mono_at_sim_zero"], ".3f") + "（"
                     + str(timebase.get("source")) + "；残差 "
                     + fmt(timebase.get("refine_mean_dist_cm"), 1) + " cm）")
    calibration = summary.get("calibration") or {}
    if calibration:
        lines.append("- 发射角约定（launch 记录拟合）：yaw +"
                     + fmt(math.degrees(calibration.get("yaw_convention", 0.0)), 2)
                     + "°，pitch +"
                     + fmt(math.degrees(calibration.get("pitch_convention", 0.0)), 2)
                     + "°（std "
                     + fmt(calibration.get("pitch_convention_std_deg"), 2) + "°）；弹速 "
                     + fmt(calibration.get("bullet_speed"), 1) + " m/s")
    lines.append("")
    if summary["warnings"]:
        lines.append("**告警：**")
        for warning in summary["warnings"]:
            lines.append("- " + warning)
        lines.append("")

    lines.append("## 1. 分数与覆盖率")
    lines.append("")
    lines.append("| 场景 | # | 状态 | shots | hits | acc% | DPS | off | test_s | launches | "
                 "launch/s | 上界DPS | control% | observed% | shootreq% | TRACK% | TEMP_LOST% | "
                 "reacq | proc p50/p95 ms | age p50/p95 ms | det均值 | overwritten/帧 |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for entry in summary["attempts"]:
        score = entry.get("score") or {}
        coverage = entry.get("coverage") or {}
        processing = coverage.get("processing_ms") or {}
        age = coverage.get("age_ms") or {}
        overwritten = entry.get("overwritten") or {}
        phases = coverage.get("phase_percent") or {}
        lines.append("| " + " | ".join(str(x) for x in [
            entry["scene"], entry["attempt"], entry.get("status"),
            score.get("shots", "-"), score.get("hits", "-"),
            fmt(score.get("accuracy_percent")), fmt(score.get("dps")),
            score.get("off_target", "-"), fmt(score.get("test_seconds"), 1),
            entry.get("launches_actual", "-"), fmt(entry.get("launches_per_second"), 1),
            fmt(entry.get("upper_bound_dps"), 1),
            fmt(coverage.get("control_percent"), 1),
            fmt(coverage.get("observed_percent"), 1),
            fmt(coverage.get("shoot_request_percent"), 1),
            fmt(phases.get("TRACKING"), 1), fmt(phases.get("TEMP_LOST"), 1),
            coverage.get("reacquired", "-"),
            fmt(processing.get("p50"), 1) + "/" + fmt(processing.get("p90"), 1),
            fmt(age.get("p50"), 1) + "/" + fmt(age.get("p90"), 1),
            fmt(coverage.get("detections_mean")),
            str(overwritten.get("overwritten", "-")) + "/"
            + str(coverage.get("frames", "-"))]) + " |")
    lines.append("")

    lines.append("## 2. 跟踪相位与 diagnostic 分布")
    lines.append("")
    lines.append("| 场景 | # | phase 分布 | diagnostic 分布 | TEMP_LOST 次数/平均时长 | "
                 "目标位置唯一/帧 | 指令唯一/帧 | 相位切换 |")
    lines.append("|---|---|---|---|---|---|---|---|")
    for entry in summary["attempts"]:
        coverage = entry.get("coverage") or {}
        frames = max(1, coverage.get("frames", 1))
        phases = ", ".join(str(name) + ":" + str(int(value)) + "（"
                           + format(100.0 * value / frames, ".0f") + "%）"
                           for name, value in sorted((coverage.get("phase_counts") or {}).items(),
                                                    key=lambda item: -item[1]))
        diagnostics = ", ".join(str(name) + ":" + str(int(value))
                                for name, value in
                                (coverage.get("diagnostic_counts") or {}).items())
        transitions = ", ".join(str(name) + ":" + str(int(value)) for name, value in
                                (coverage.get("phase_transitions") or {}).items())
        lines.append("| " + " | ".join(str(x) for x in [
            entry["scene"], entry["attempt"], phases or "-", diagnostics or "-",
            str(coverage.get("temp_lost_episodes", "-")) + " / "
            + fmt(coverage.get("temp_lost_mean_s"), 2) + " s",
            str(coverage.get("target_position_unique", "-")) + "/"
            + str(coverage.get("target_position_frames", "-")),
            str(coverage.get("command_unique", "-")) + "/"
            + str(coverage.get("command_frames", "-")), transitions or "-"]) + " |")
    lines.append("")

    lines.append("## 3. GT 关联（aim 位置/指令角 vs /tf 真值）")
    lines.append("")
    lines.append("| 场景 | # | n | bias x/y/z (cm) | bias 模长 (cm) | corrected p50/p90 (cm) | "
                 "yaw err median/p90 (°) | pitch err median/p90 (°) |")
    lines.append("|---|---|---|---|---|---|---|---|")
    for entry in summary["attempts"]:
        gt_aim = entry.get("gt_aim") or {}
        if not gt_aim.get("n"):
            lines.append("| " + " | ".join(str(x) for x in
                                           [entry["scene"], entry["attempt"], 0]) + " | - | - | - | - | - |")
            continue
        bias = gt_aim.get("bias_m") or [0, 0, 0]
        yaw = gt_aim.get("yaw_error") or {}
        pitch = gt_aim.get("pitch_error") or {}
        lines.append("| " + " | ".join(str(x) for x in [
            entry["scene"], entry["attempt"], gt_aim["n"],
            fmt(100 * bias[0]) + "/" + fmt(100 * bias[1]) + "/" + fmt(100 * bias[2]),
            fmt(100 * gt_aim.get("bias_norm_m")),
            fmt(100 * gt_aim.get("corrected_norm_p50_m")) + "/"
            + fmt(100 * gt_aim.get("corrected_norm_p90_m")),
            fmt(yaw.get("median_deg")) + "/" + fmt(yaw.get("p90_abs_deg")),
            fmt(pitch.get("median_deg")) + "/" + fmt(pitch.get("p90_abs_deg"))]) + " |")
    lines.append("")
    lines.append("位置误差 = aim 报告目标位置 - 最近 GT 装甲板 CENTER（相对云台原点，map/训练世界系）。"
                 "bias 是 GT CENTER 与程序/实际弹着的固定几何偏移，单列；corrected 是去掉 bias 后的抖动。"
                 "pitch 误差 = 程序弹道解（由 aim 报告位置算得）相对 GT 所需仰角的仰角差，"
                 "正值=命令弹道偏高。它与指令数值无关，因此换了瞄准实现也成立。"
                 "运动目标的 yaw 指令含主动提前量，故 yaw 误差为含提前量的合成量。")
    lines.append("")

    lines.append("## 4. 弹道分类与可转化命中上界")
    lines.append("")
    lines.append("| 场景 | # | launches | Armor | Body | Env | QF | Expired | 未决 | "
                 "弹着偏移 cm | 命中区 p90 cm | 近失<4/擦边4-8/远失>8 | QF可转化 | 总可转化 | "
                 "归零上界命中 | 上界DPS | 含QF命中率% |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for entry in summary["attempts"]:
        ball = entry.get("ballistics") or {}
        if not ball.get("launches"):
            lines.append("| " + " | ".join(str(x) for x in [
                entry["scene"], entry["attempt"], 0]) + " | - | - | - | - | - | - | - | - | - | "
                "- | - | - | - |")
            continue
        kinds = ball.get("kinds") or {}
        classes = ball.get("miss_classes_bias_corrected") or {}
        lines.append("| " + " | ".join(str(x) for x in [
            entry["scene"], entry["attempt"], ball["launches"],
            kinds.get("Armor", 0), kinds.get("Body", 0), kinds.get("Environment", 0),
            kinds.get("QueryFailure", 0), kinds.get("Expired", 0),
            kinds.get("Unresolved", 0), fmt(ball.get("impact_offset_norm_cm"), 1),
            fmt(ball.get("hit_zone_radius_cm"), 1),
            str(classes.get("near_lt4cm", 0)) + "/" + str(classes.get("edge_4_8cm", 0))
            + "/" + str(classes.get("far_gt8cm", 0)),
            ball.get("convertible_qf", 0), ball.get("convertible_total", 0),
            entry.get("upper_bound_hits", ball.get("upper_bound_hits", 0)),
            fmt(entry.get("upper_bound_dps"), 1),
            fmt(entry.get("hit_rate_incl_qf_percent"), 1)]) + " |")
    lines.append("")
    lines.append("距离 = 弹道采样点到最近 GT 装甲板 CENTER 的最小距离，按真实 Armor 命中估计的系统"
                 "弹着偏移修正（原始未修正口径见 summary.json 的 miss_classes_raw）。QueryFailure 计入"
                 "“潜在命中”仅是推断：其轨迹终点与真实命中点到 GT CENTER 的距离相当。")
    lines.append("")

    lines.append("## 5. 开火门控（io.jsonl 写帧）")
    lines.append("")
    lines.append("| 场景 | # | 写帧 | cmd_control% | cmd_shoot% | can_control% | can_fire% | "
                 "拒绝原因 | settled 子原因 | 推定容差 yaw/pitch/jump |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|")
    for entry in summary["attempts"]:
        io = entry.get("io") or {}
        if not io.get("write_frames"):
            lines.append("| " + " | ".join(str(x) for x in
                                           [entry["scene"], entry["attempt"], 0]) + " | - | - | - | - | - | - | - |")
            continue
        denied = ", ".join(str(name) + ":" + str(int(value)) for name, value in
                           (io.get("denied") or {}).items())
        sub = ", ".join(str(name) + ":" + str(int(value)) for name, value in
                        (io.get("settled_sub_reasons") or {}).items())
        tolerances = io.get("settled_tolerances") or {}
        tolerance_text = (str(tolerances.get("fire_tolerance_rad")) + "/"
                          + str(tolerances.get("fire_pitch_tolerance_rad")) + "/"
                          + str(tolerances.get("fire_command_jump_rad")) + "（"
                          + str(tolerances.get("source")) + "）")
        lines.append("| " + " | ".join(str(x) for x in [
            entry["scene"], entry["attempt"], io["write_frames"],
            fmt(io.get("cmd_control_percent"), 1), fmt(io.get("cmd_shoot_percent"), 1),
            fmt(io.get("can_control_percent"), 1), fmt(io.get("can_fire_percent"), 1),
            denied or "-", sub or "-", tolerance_text]) + " |")
    lines.append("")

    lines.append("## 6. 按场景汇总")
    lines.append("")
    lines.append("| 场景 | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | "
                 "acc% best/mean±std | 含QF命中率 mean | control% mean | hits/shots | off |")
    lines.append("|---|---|---|---|---|---|---|---|---|")
    for scene, aggregate in (summary.get("aggregate") or {}).items():
        lines.append("| " + " | ".join([
            scene, str(aggregate["attempts"]),
            fmt(aggregate["dps_best"]) + " / " + fmt(aggregate["dps_mean"]) + "±"
            + fmt(aggregate["dps_std"]),
            fmt(aggregate.get("upper_bound_dps_best")) + " / "
            + fmt(aggregate.get("upper_bound_dps_mean")),
            fmt(aggregate["accuracy_best"]) + " / " + fmt(aggregate["accuracy_mean"]) + "±"
            + fmt(aggregate["accuracy_std"]),
            fmt(aggregate.get("hit_rate_incl_qf_mean"), 1),
            fmt(aggregate.get("control_percent_mean"), 1),
            str(aggregate["hits_total"]) + "/" + str(aggregate["shots_total"]),
            str(aggregate["off_target_total"])]) + " |")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("生成：python3 experiments/analyze_run.py <run>；真值仅用于离线评估，不参与在线控制。")
    return "\n".join(lines) + "\n"


def compare_runs(paths, labels, scene, attempt, out, json_only):
    """Analyze several run directories with identical filters and emit one comparison."""
    import types
    labels = labels or [path.name for path in paths]
    runs = []
    for label, path in zip(labels, paths):
        namespace = types.SimpleNamespace(run=path, out=None, scene=scene,
                                          attempt=attempt, json_only=True)
        summary, _ = analyze(namespace)
        runs.append({"label": label, "dir": str(path), "summary": summary})
    deltas = compare_deltas(runs) if len(runs) == 2 else {}
    out.mkdir(parents=True, exist_ok=True)
    payload = {
        "runs": [{"label": run["label"], "dir": run["dir"],
                  "run": run["summary"]["run"],
                  "aggregate": run["summary"].get("aggregate"),
                  "warnings": run["summary"].get("warnings")} for run in runs],
        "deltas": deltas,
    }
    (out / "compare.json").write_text(json.dumps(payload, indent=2, ensure_ascii=False))
    if not json_only:
        (out / "compare.md").write_text(render_compare(runs, deltas, out),
                                        encoding="utf-8")
    return {"compare_md": None if json_only else str(out / "compare.md"),
            "compare_json": str(out / "compare.json"),
            "runs": labels,
            "deltas": deltas}


def compare_deltas(runs):
    """Per-scene delta of the second run against the first (B - A)."""
    first, second = runs[0]["summary"], runs[1]["summary"]

    def flatten(summary):
        return dict(summary.get("aggregate") or {})

    a, b = flatten(first), flatten(second)
    deltas = {}
    for scene in sorted(set(a) | set(b), key=lambda name: SCENES.get(name, 9)):
        if scene not in a or scene not in b:
            deltas[scene] = {"note": "scene missing in one run"}
            continue
        deltas[scene] = {
            "dps_best": b[scene]["dps_best"] - a[scene]["dps_best"],
            "dps_mean": b[scene]["dps_mean"] - a[scene]["dps_mean"],
            "upper_bound_dps_best": (b[scene].get("upper_bound_dps_best") or 0.0) -
            (a[scene].get("upper_bound_dps_best") or 0.0),
            "accuracy_best": b[scene]["accuracy_best"] - a[scene]["accuracy_best"],
            "control_percent_mean": (b[scene].get("control_percent_mean") or 0.0) -
            (a[scene].get("control_percent_mean") or 0.0),
            "hits_total": b[scene]["hits_total"] - a[scene]["hits_total"],
            "shots_total": b[scene]["shots_total"] - a[scene]["shots_total"],
            "reacquired_total": (b[scene].get("reacquired_total") or 0) -
            (a[scene].get("reacquired_total") or 0),
        }
    return deltas


def _scene_order(entry):
    return (SCENES.get(entry["scene"], 9), entry["attempt"])


def render_compare(runs, deltas, out):
    lines = []
    lines.append("# 闭环 run 对比")
    lines.append("")
    lines.append("输出目录：`" + str(out) + "`。口径与 analyze_run.py 单 run 一致；"
                 "QF 单列，可转化上界为推断值。")
    lines.append("")
    lines.append("## 0. run 清单")
    lines.append("")
    lines.append("| 标签 | 目录 | 距离 m | 后端 | 每窗口 s | 构建/tracking sha256 |")
    lines.append("|---|---|---|---|---|---|")
    for run in runs:
        meta = run["summary"]["run"]
        hashes = (meta.get("provenance") or {}).get("inputs_sha256") or {}
        short = {Path(key).name: value[:12] for key, value in hashes.items()
                 if Path(key).name in ("training", "lesson05_tracking.yaml")}
        lines.append("| " + " | ".join(str(x) for x in [
            run["label"], run["dir"], meta.get("target_distance_m"),
            meta.get("detector"), meta.get("seconds_per_window"),
            json.dumps(short, ensure_ascii=False)]) + " |")
    lines.append("")

    lines.append("## 1. 每 attempt 明细")
    lines.append("")
    lines.append("| run | 场景 | # | 状态 | shots | hits | acc% | DPS | 上界DPS | off | "
                 "launch/s | control% | TRACK% | reacq | proc p50/p95 ms | age p50/p95 ms |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for run in runs:
        for entry in sorted(run["summary"]["attempts"], key=_scene_order):
            score = entry.get("score") or {}
            coverage = entry.get("coverage") or {}
            processing = coverage.get("processing_ms") or {}
            age = coverage.get("age_ms") or {}
            phases = coverage.get("phase_percent") or {}
            lines.append("| " + " | ".join(str(x) for x in [
                run["label"], entry["scene"], entry["attempt"], entry.get("status"),
                score.get("shots", "-"), score.get("hits", "-"),
                fmt(score.get("accuracy_percent")), fmt(score.get("dps")),
                fmt(entry.get("upper_bound_dps"), 1),
                score.get("off_target", "-"), fmt(entry.get("launches_per_second"), 1),
                fmt(coverage.get("control_percent"), 1),
                fmt(phases.get("TRACKING"), 1), coverage.get("reacquired", 0),
                fmt(processing.get("p50"), 1) + "/" + fmt(processing.get("p90"), 1),
                fmt(age.get("p50"), 1) + "/" + fmt(age.get("p90"), 1)]) + " |")
    lines.append("")

    lines.append("## 2. 弹道与门控")
    lines.append("")
    lines.append("| run | 场景 | # | Armor | Body | Env | QF | Expired | QF可转化 | 总可转化 | "
                 "归零上界命中 | 近失<4/擦边4-8/远失>8 | can_fire% | settled 子原因 top2 |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for run in runs:
        for entry in sorted(run["summary"]["attempts"], key=_scene_order):
            ball = entry.get("ballistics") or {}
            kinds = ball.get("kinds") or {}
            classes = ball.get("miss_classes_bias_corrected") or {}
            io = entry.get("io") or {}
            sub = ", ".join(str(name) + ":" + str(int(value)) for name, value in
                            (io.get("settled_sub_reasons") or {}).items())
            lines.append("| " + " | ".join(str(x) for x in [
                run["label"], entry["scene"], entry["attempt"],
                kinds.get("Armor", 0), kinds.get("Body", 0), kinds.get("Environment", 0),
                kinds.get("QueryFailure", 0), kinds.get("Expired", 0),
                ball.get("convertible_qf", 0), ball.get("convertible_total", 0),
                entry.get("upper_bound_hits", ball.get("upper_bound_hits", 0)),
                str(classes.get("near_lt4cm", 0)) + "/" + str(classes.get("edge_4_8cm", 0))
                + "/" + str(classes.get("far_gt8cm", 0)),
                fmt(io.get("can_fire_percent"), 1), sub or "-"]) + " |")
    lines.append("")

    lines.append("## 3. 诊断分布（每 attempt top3）")
    lines.append("")
    lines.append("| run | 场景 | # | diagnostic 分布 |")
    lines.append("|---|---|---|---|")
    for run in runs:
        for entry in sorted(run["summary"]["attempts"], key=_scene_order):
            coverage = entry.get("coverage") or {}
            diagnostics = list((coverage.get("diagnostic_counts") or {}).items())[:3]
            lines.append("| " + " | ".join(str(x) for x in [
                run["label"], entry["scene"], entry["attempt"],
                ", ".join(str(name) + ":" + str(int(value))
                          for name, value in diagnostics) or "-"]) + " |")
    lines.append("")

    lines.append("## 4. 场景汇总对比")
    lines.append("")
    lines.append("| 场景 | run | attempts(ok) | DPS best/mean±std | 上界DPS best/mean | "
                 "acc% best/mean | 含QF命中率 mean | control% mean | reacq | hits/shots |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|")
    for scene in SCENE_ORDER:
        for run in runs:
            aggregate = (run["summary"].get("aggregate") or {}).get(scene)
            if not aggregate:
                continue
            lines.append("| " + " | ".join(str(x) for x in [
                scene, run["label"], aggregate["attempts"],
                fmt(aggregate["dps_best"]) + " / " + fmt(aggregate["dps_mean"]) + "±"
                + fmt(aggregate["dps_std"]),
                fmt(aggregate.get("upper_bound_dps_best")) + " / "
                + fmt(aggregate.get("upper_bound_dps_mean")),
                fmt(aggregate["accuracy_best"]) + " / " + fmt(aggregate["accuracy_mean"]),
                fmt(aggregate.get("hit_rate_incl_qf_mean"), 1),
                fmt(aggregate.get("control_percent_mean"), 1),
                aggregate.get("reacquired_total", 0),
                str(aggregate["hits_total"]) + "/" + str(aggregate["shots_total"])]) + " |")
    lines.append("")
    if deltas:
        lines.append("## 5. 差值（B - A，按场景汇总）")
        lines.append("")
        lines.append("| 场景 | ΔDPS best | ΔDPS mean | Δ上界DPS best | Δacc best | "
                     "Δcontrol% | Δshots | Δhits | Δreacq |")
        lines.append("|---|---|---|---|---|---|---|---|---|")
        for scene, delta in deltas.items():
            if "note" in delta:
                lines.append("| " + scene + " | " + delta["note"] + " | | | | | | | |")
                continue
            lines.append("| " + " | ".join([
                scene, fmt(delta["dps_best"]), fmt(delta["dps_mean"]),
                fmt(delta["upper_bound_dps_best"]), fmt(delta["accuracy_best"]),
                fmt(delta["control_percent_mean"]), fmt(delta["shots_total"], 0),
                fmt(delta["hits_total"], 0), fmt(delta["reacquired_total"], 0)]) + " |")
        lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("生成：python3 experiments/analyze_run.py --compare RUN_A RUN_B "
                 "[--labels A,B]；每个 run 的 summary.json/md 也一并更新。")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description="Analyze / compare closed-loop bench run directories")
    parser.add_argument("run", nargs="+", type=Path, help="one run directory, or several with --compare")
    parser.add_argument("--out", type=Path, default=None,
                        help="output directory (default: the run directory / a compare folder)")
    parser.add_argument("--scene", default=None, help="comma list: static,translation,rotation")
    parser.add_argument("--attempt", default=None, help="comma list of attempt numbers")
    parser.add_argument("--json-only", action="store_true")
    parser.add_argument("--compare", action="store_true",
                        help="treat every positional argument as a run and emit one comparison table")
    parser.add_argument("--labels", default=None,
                        help="comma list of labels for --compare (default: directory names)")
    args = parser.parse_args()
    if args.compare or len(args.run) > 1:
        labels = None
        if args.labels:
            labels = [value.strip() for value in args.labels.split(",")]
            if len(labels) != len(args.run):
                raise SystemExit("--labels count must match the number of runs")
        paths = [path.resolve() for path in args.run]
        out = args.out or paths[-1].parent / ("compare_" + "_".join(
            (labels or [path.name for path in paths])))
        result = compare_runs(paths, labels, args.scene, args.attempt, out,
                              args.json_only)
        print(json.dumps(result, ensure_ascii=False))
        return 0
    summary, out_dir = analyze(args)
    print(json.dumps({"summary": str(out_dir / "summary.json"),
                      "markdown": None if args.json_only else str(out_dir / "summary.md"),
                      "attempts": len(summary["attempts"]),
                      "upper_bound_dps": {entry["stem"]: entry.get("upper_bound_dps")
                                          for entry in summary["attempts"]},
                      "warnings": summary["warnings"]}, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
