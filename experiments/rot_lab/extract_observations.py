"""Extract the exact observation stream fed to the C++ RotationEstimator from a bench run.

The online runtime calls RotationEstimator::observe(t, raw_position, plate_normal) only on
frames where PnP/mesh refinement produced a fresh accepted observation.  Both quantities
are reconstructed bit-accurately from aim.jsonl:

  raw_position = R_imu * (R_camera2gimbal * plate_t_camera + t_camera2gimbal)
  plate_normal = logged plate_normal (already in the IMU-stable gimbal frame)

(see src/lesson04_runtime.cpp: next.position = R * center_pose_camera->translation + offset
 with R = imu * camera_to_gimbal, offset = imu * camera_to_gimbal_translation, and
 plate_normal = R * model_rotation.col(2)).  For all checked rows this reconstruction
 matches the logged (possibly filter-modified) position to <1e-9 m, so it is exact.

Outputs (prefix given with --out):
  <prefix>_obs.txt        "t px py pz nx ny nz" one line per observation, t = capture time
  <prefix>_obs_meta.jsonl one row per observation: aim-row index, capture_t, diagnostic
  <prefix>_frames.jsonl   every aim row with the fields the attribution needs (parsed
                          estimator state + reason), so replay can be joined per frame.
  <prefix>_params.txt     RotationParameters actually active in the run (from the tracking
                          YAML recorded in provenance / --tracking), as "key value" lines.
  <prefix>_windows.json   scored windows (monotonic seconds) per attempt.

Read-only with respect to the run directory: never rewrites bench artifacts.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import yaml

SUCCESS_MARKERS = (
    "PnP + statistical mesh observable fit",
    "mesh refinement rejected; approximate pose fallback",
    "approximate lightbar model",
)
FAIL_MARKERS = (
    "no associated detection",
    "no feasible PnP candidate",
    "observation beyond max target range",
    "mesh observable refinement rejected",
    "invalid CENTER conversion",
    "no declared observation model",
)

ROTATION_KEYS = {
    "window_ms": ("window_s", 1e-3),
    "min_window_ms": ("min_window_s", 1e-3),
    "min_samples": ("min_samples", 1.0),
    "nominal_radius_m": ("nominal_radius", 1.0),
    "min_rate_rad": ("min_rate", 1.0),
    "max_rate_rad": ("max_rate", 1.0),
    "max_phase_residual_deg": ("max_phase_residual_rad", np.pi / 180.0),
    "min_lateral_span_mm": ("min_lateral_span_m", 1e-3),
    "max_gap_ms": ("max_gap_s", 1e-3),
    "max_depth_deviation_mm": ("max_depth_deviation_m", 1e-3),
    "phase_max_lateral_ratio": ("phase_max_lateral_ratio", 1.0),
    "max_lateral_outlier_run": ("max_lateral_outlier_run", 1.0),
    "latch_ms": ("latch_s", 1e-3),
    "min_normal_azimuth_span_deg": ("min_normal_azimuth_span_deg", 1.0),
}


def qmat(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def parse_calibration(run):
    with open(run / "simulation.yaml") as fh:
        y = yaml.safe_load(fh)
    r = np.array(y.get("R_camera2gimbal", [1, 0, 0, 0, 1, 0, 0, 0, 1]), dtype=float).reshape(3, 3)
    t = np.array(y.get("t_camera2gimbal", [0, 0, 0]), dtype=float)
    return r, t


def load_tracking_params(run, override=None):
    path = override
    if path is None:
        provenance = run / "provenance.json"
        if provenance.exists():
            prov = json.loads(provenance.read_text())
            path = prov.get("tracking_config")
        if path is None:
            path = "/home/minsu/RM/hnurmvision_edu/configs/lesson05_tracking.yaml"
    with open(path) as fh:
        y = yaml.safe_load(fh)
    rot = y.get("rotation_model") or {}
    params = {}
    for key, (name, scale) in ROTATION_KEYS.items():
        if key in rot and rot[key] is not None:
            params[name] = float(rot[key]) * scale
            if name in ("min_samples", "max_lateral_outlier_run"):
                params[name] = int(round(params[name]))
    return params, str(path)


def parse_rotation_value(text):
    """Parse RotationEstimator::debug_string() -> (valid, omega, lateral_residual, slots, samples, reason)."""
    parts = text.split("/")
    if len(parts) == 4:
        try:
            return True, float(parts[0][4:]), float(parts[1]), int(parts[2]), int(parts[3]), ""
        except ValueError:
            pass
    reason = parts[2] if len(parts) > 2 else text
    return False, 0.0, 0.0, 0, 0, reason


def is_observation(row):
    diag = row.get("diagnostic") or ""
    if not any(marker in diag for marker in SUCCESS_MARKERS):
        return False
    if any(marker in diag for marker in FAIL_MARKERS):
        return False
    return "plate_t_camera" in row and "imu" in row


def windows(run):
    out = {}
    run_json = json.loads((run / "run.json").read_text())
    for action in run_json.get("actions") or []:
        purpose = action.get("purpose", "")
        stem = purpose.split("(")[1].rstrip(")") if "(" in purpose else None
        if stem is None:
            continue
        kind = purpose.split(" ")[0]
        if kind in ("clear", "start", "stop"):
            out.setdefault(stem, {})[kind] = action["t"]
    return out, run_json


def main(args):
    run = Path(args.run).resolve()
    r_c2g, t_c2g = parse_calibration(run)
    params, tracking_path = load_tracking_params(run, args.tracking)

    rows = [json.loads(line) for line in open(run / "aim.jsonl")]
    frames = []
    obs_meta, obs_lines = [], []
    last_t = -1.0
    for index, row in enumerate(rows):
        capture_t = row.get("capture_t", row.get("t", 0.0))
        valid, omega, lat_res, slots, samples, reason = parse_rotation_value(row.get("rotation", ""))
        frame = {
            "i": index,
            "t": row.get("t", 0.0),
            "capture_t": capture_t,
            "processing_ms": row.get("processing_ms", 0.0),
            "age_ms": row.get("age_ms", 0.0),
            "phase": row.get("phase", ""),
            "observed": int(row.get("observed") or 0),
            "velocity_valid": int(row.get("velocity_valid") or 0),
            "control": int(row.get("control") or 0),
            "shoot_request": int(row.get("shoot_request") or 0),
            "rotation_used": int(row.get("rotation_used") or 0),
            "est_valid": int(valid),
            "est_omega": omega,
            "est_lateral_residual": lat_res,
            "est_slots": slots,
            "est_samples": samples,
            "est_reason": reason,
            "diagnostic": row.get("diagnostic", ""),
            "yaw": row.get("yaw", 0.0),
            "pitch": row.get("pitch", 0.0),
            "target_distance": row.get("target_distance", 0.0),
            "impact_facing": row.get("impact_facing", 1.0),
            "detections": int(row.get("detections") or 0),
            "roi_recovery": int(row.get("roi_recovery") or 0),
            "reacquired": int(row.get("reacquired") or 0),
            "stable_frames": int(row.get("stable_frames") or 0),
            "frame": int(row.get("frame") or 0),
        }
        if "position" in row:
            frame["position"] = [float(x) for x in row["position"]]
        if "velocity" in row:
            frame["velocity"] = [float(x) for x in row["velocity"]]
        if "plate_normal" in row:
            frame["plate_normal"] = [float(x) for x in row["plate_normal"]]
        if "imu" in row:
            frame["imu"] = [float(x) for x in row["imu"]]
        if "plate_t_camera" in row:
            frame["plate_t_camera"] = [float(x) for x in row["plate_t_camera"]]
        if "target_distance" in row:
            frame["target_distance"] = float(row["target_distance"])
        if "impact_facing" in row:
            frame["impact_facing"] = float(row["impact_facing"])
        if is_observation(row):
            imu = qmat(row["imu"])
            pos = imu @ (r_c2g @ np.array(row["plate_t_camera"], dtype=float) + t_c2g)
            normal = np.array(row["plate_normal"], dtype=float)
            if np.linalg.norm(normal) > 0.5 and np.all(np.isfinite(pos)) and np.all(np.isfinite(normal)):
                t = capture_t
                if t > last_t:
                    last_t = t
                    obs_lines.append("%.9f %.9f %.9f %.9f %.9f %.9f %.9f"
                                     % (t, pos[0], pos[1], pos[2], normal[0], normal[1], normal[2]))
                    obs_meta.append({"i": index, "capture_t": t, "diagnostic": row.get("diagnostic", ""),
                                     "position": pos.tolist(), "normal": normal.tolist()})
                    frame["fed_observation"] = 1
                    frame["raw_position"] = pos.tolist()
                else:
                    frame["fed_observation"] = 0
            else:
                frame["fed_observation"] = 0
        else:
            frame["fed_observation"] = 0
        frames.append(frame)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(str(out) + "_obs.txt", "w") as fh:
        fh.write("\n".join(obs_lines) + ("\n" if obs_lines else ""))
    with open(str(out) + "_obs_meta.jsonl", "w") as fh:
        for meta in obs_meta:
            fh.write(json.dumps(meta) + "\n")
    with open(str(out) + "_frames.jsonl", "w") as fh:
        for frame in frames:
            fh.write(json.dumps(frame) + "\n")
    default_params = {
        "window_s": 1.20, "min_window_s": 0.35, "min_samples": 8, "max_gap_s": 0.25,
        "nominal_radius": 0.21, "min_rate": 0.8, "max_rate": 9.0,
        "max_phase_residual_rad": 8.0 * np.pi / 180.0, "min_lateral_span_m": 0.06,
        "min_normal_azimuth_span_deg": 18.0, "max_depth_deviation_m": 1.0,
        "phase_max_lateral_ratio": 1.05, "max_lateral_outlier_run": 10, "latch_s": 0.45,
    }
    merged = dict(default_params)
    merged.update(params)
    with open(str(out) + "_params.txt", "w") as fh:
        for key in sorted(merged):
            fh.write("%s %s\n" % (key, merged[key]))
    try:
        window_map, run_json = windows(run)
        with open(str(out) + "_windows.json", "w") as fh:
            json.dump({"windows": window_map,
                       "run": {k: run_json.get(k) for k in
                               ("started_monotonic", "finished_monotonic", "attempts", "scenes")},
                       "tracking_config": tracking_path, "params": merged}, fh, indent=1)
    except Exception as error:  # noqa: BLE001
        print("warning: windows extraction failed:", error, file=sys.stderr)
    print("run=%s rows=%d observations=%d tracking=%s" % (run, len(rows), len(obs_lines), tracking_path))
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--out", required=True)
    ap.add_argument("--tracking", default=None)
    a = ap.parse_args()
    sys.exit(main(a))
