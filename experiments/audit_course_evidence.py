"""Verify archived course submissions and Daedalus score exports without launching the system."""

import argparse
import hashlib
import json
import math
from pathlib import Path
from zipfile import ZipFile

import cv2

try:
    import tomllib
except ModuleNotFoundError:
    import tomli as tomllib


PHASES = {"near": ("static",), "far": ("static",), "motion": ("translation", "rotation")}
PANEL_SLOTS = {"static": 0, "translation": 1, "rotation": 2}
LOCAL_DISTANCES = {"near": 3.0, "far": 6.0, "motion": 4.5}


def load(path):
    return json.loads(path.read_text())


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def digest(path):
    hasher = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            hasher.update(chunk)
    return hasher.hexdigest()


def verify_panel(run_dir, record, scene, number, actions):
    stem = f"{scene}_{number}"
    location = f"{run_dir.name}/{stem}"
    require(record["stem"] == stem and record["scene"] == scene and record["attempt"] == number,
            f"Attempt order mismatch: {location}")
    require(record["status"] == "ok" and record["scored_ok"] and not record["failures"] and not record["retries"],
            f"Invalid attempt: {location}")
    bounds = [a for a in actions if a["key"] == "F7" and a["purpose"] in
              (f"start scored window ({stem})", f"stop scored window ({stem})")]
    require(len(bounds) == 2 and bounds[0]["t"] < bounds[1]["t"] and
            all(abs(a["t"] - record[k]) <= 1e-6 for a, k in zip(bounds, ("start", "end"))),
            f"Missing or inconsistent window boundaries: {location}")
    require(not any(bounds[0]["t"] < a["t"] < bounds[1]["t"] for a in actions),
            f"Logged action within score window: {location}")
    panel_file = run_dir / f"{stem}_scores.json"
    panel = load(panel_file)
    active = [row for row in panel["targets"] if row["test_seconds"] > 0]
    slot = PANEL_SLOTS[scene]
    require(len(active) == 1 and active[0]["target"] == slot == record["score_slot"],
            f"Ambiguous or incorrect panel slot: {location}")
    require(all(row is active[0] or not any(row[k] for k in ("test_seconds", "damage", "hits", "shots"))
                for row in panel["targets"]), f"Unexpected rows in active panel export: {location}")
    row = active[0]
    elapsed, damage = row["test_seconds"], row["damage"]
    require(math.isfinite(elapsed) and math.isfinite(damage) and damage >= 0 and
            0 <= row["hits"] <= row["shots"] and math.isclose(damage, row["hits"] * panel["damage_per_hit"]),
            f"Inconsistent panel values: {location}")
    require(math.isclose(damage / elapsed, row["dps"], rel_tol=1e-10), f"DPS mismatch: {location}")
    timing = load(run_dir / f"{stem}_timing.json")
    require(row == record["score"] == timing["score"] and not timing["training_died"],
            f"Panel and attempt logs disagree: {location}")
    return {"dps": damage / elapsed, "seconds": elapsed, "hits": row["hits"], "shots": row["shots"],
            "panel": str(panel_file), "panel_sha256": digest(panel_file)}


def verify_assessment(root, repo, archived_bench):
    sessions = {}
    recorded_inputs = {}
    phase_configs = {}
    for backend in ("opencv", "hybrid"):
        previous_finish = 0
        for phase, scenes in PHASES.items():
            directory = root / f"{backend}_{phase}"
            run = load(directory / "run.json")
            require(run["detector"] == backend and run["scenes"] == list(scenes)
                    and run["attempts_per_scene"] == 2 and run["ok"] and not run["training_restarts"],
                    f"Incorrect run conditions: {directory.name}")
            require(run["started_monotonic"] >= previous_finish, f"Phase order mismatch: {directory.name}")
            previous_finish = run["finished_monotonic"]
            config_hashes = {name: digest(directory / name)
                             for name in ("config.toml", "simulation.yaml", "tracking_config.yaml")}
            require(phase_configs.setdefault(phase, config_hashes) == config_hashes,
                    f"The paired backends used different saved configurations: {phase}")
            settings = tomllib.loads((directory / "config.toml").read_text())["training"]
            distance = abs(settings["observer"][0] - settings["targets_x"])
            require(math.isclose(distance, LOCAL_DISTANCES[phase]), f"Unexpected local distance: {directory.name}")
            local_conditions = {"longitudinal_distance_m": distance}
            if phase == "motion":
                speed = math.tau * settings["translation_amplitude"] / settings["translation_period"]
                require(math.isclose(speed, 1.0, rel_tol=1e-6) and math.isclose(settings["rotation_speed"], 2.0),
                        f"Unexpected local motion settings: {directory.name}")
                local_conditions.update(translation_peak_m_s=speed, rotation_rad_s=settings["rotation_speed"])
            pairs = [(scene, number) for scene in scenes for number in (1, 2)]
            rows = run["attempts"]
            require(len(rows) == len(pairs), f"Unexpected attempt count: {directory.name}")
            actions = run["actions"]
            require(all(a["key"] in ("F6", "F7", "F8", "F9") for a in actions)
                    and all(first["t"] < second["t"] for first, second in zip(actions, actions[1:])),
                    f"Invalid logged action sequence: {directory.name}")
            require(all(a["end"] < b["start"] for a, b in zip(rows, rows[1:])),
                    f"Attempts overlap or are out of order: {directory.name}")
            verified = {scene: [] for scene in scenes}
            for (scene, number), row in zip(pairs, rows):
                verified[scene].append(verify_panel(directory, row, scene, number, actions))
            returns = {process["role"]: process["returncode"] for process in run["process_returns"]}
            require(returns["training"] == 0, f"Training did not exit cleanly: {directory.name}")
            sessions[directory.name] = {"attempts": verified, "process_returncodes": returns,
                                        "config_sha256": config_hashes, "local_conditions": local_conditions,
                                        "best_dps": {scene: max(s["dps"] for s in records)
                                                     for scene, records in verified.items()}}
            for path, expected in load(directory / "provenance.json")["inputs_sha256"].items():
                full_path = (repo / path).resolve()
                require(recorded_inputs.setdefault(full_path, expected) == expected,
                        f"Conflicting historical digest for {full_path}")
    provenance = []
    for path, expected in sorted(recorded_inputs.items()):
        current = digest(path) if path.is_file() else None
        entry = {"recorded_path": str(path), "recorded_sha256": expected, "current_sha256": current,
                 "status": "verified" if expected == current else "historical_file_unresolved"}
        if current != expected and path.name == "bench.py" and archived_bench and digest(archived_bench) == expected:
            entry.update(status="verified_at_archive_path", archive_path=str(archived_bench))
        provenance.append(entry)
    return {"sessions": sessions, "valid_attempts": sum(len(v) for s in sessions.values() for v in s["attempts"].values()),
            "provenance": provenance, "official_normalized_score": None}


def verify_round7(root, repo):
    # Select the published final and frozen comparison sessions, plus the near-distance supplement.
    folders = ("final_sweep_18/near", "final_config_check_21", "control_frozen_11", "base_hybrid_motion_19",
               "final_coast_20/far_opencv_base", "final_coast_20/far_hybrid_base",
               "final_coast_20/far_opencv_new", "final_coast_20/far_hybrid_new",
               "final_coast_20/motion_opencv_new", "final_coast_20/motion_hybrid_new")
    sessions = {}
    for name in folders:
        folder = root / name
        run = load(folder / "run.json")
        provenance = load(folder / "provenance.json")
        scenes, repeats = run["scenes"], run["attempts_per_scene"]
        require(run["ok"] and not run["training_restarts"] and not run["observe_only"]
                and repeats in (1, 2) and run["detector"] == provenance["detector"], f"Invalid session: {name}")
        expected = [(scene, attempt) for scene in scenes for attempt in range(1, repeats + 1)]
        records = run["attempts"]
        require(len(records) == len(expected) and all(a["end"] < b["start"] for a, b in zip(records, records[1:])),
                f"Bad attempt order: {name}")
        require(all(a["key"] in ("F6", "F7", "F8", "F9") for a in run["actions"]),
                f"Unexpected logged action: {name}")
        attempts = {scene: [] for scene in scenes}
        for (scene, attempt), record in zip(expected, records):
            attempts[scene].append(verify_panel(folder, record, scene, attempt, run["actions"]))
        config = {file: digest(folder / file) for file in ("config.toml", "simulation.yaml", "tracking_config.yaml")}
        inputs = provenance["inputs_sha256"]
        require(config["tracking_config.yaml"] == inputs[provenance["tracking_config"]],
                f"Tracking snapshot does not match the recorded input: {name}")
        simulator_hashes = {hash_value for path, hash_value in inputs.items() if Path(path).name == "daedalus"}
        require(len(simulator_hashes) == 1, f"Ambiguous simulator hash: {name}")
        settings = tomllib.loads((folder / "config.toml").read_text())["training"]
        returns = {process["role"]: process["returncode"] for process in run["process_returns"]}
        require(returns["training"] == 0, f"Training did not exit cleanly: {name}")
        sessions[name] = {
            "backend": run["detector"], "attempts": attempts, "process_returncodes": returns,
            "training_sha256": inputs[provenance["binary"]], "simulator_sha256": simulator_hashes.pop(),
            "config_sha256": config, "longitudinal_distance_m": abs(settings["observer"][0] - settings["targets_x"]),
            "translation_peak_m_s": math.tau * settings["translation_amplitude"] / settings["translation_period"],
            "rotation_rad_s": settings["rotation_speed"],
            "best_of_two_dps": {scene: max(r["dps"] for r in scores) if len(scores) == 2 else None
                                for scene, scores in attempts.items()},
        }

    baselines = {
        "opencv": ("control_frozen_11", "final_coast_20/motion_opencv_new"),
        "hybrid": ("base_hybrid_motion_19", "final_coast_20/motion_hybrid_new"),
    }
    comparisons = {}
    for backend, (base_key, new_key) in baselines.items():
        base, new = sessions[base_key], sessions[new_key]
        require(base["simulator_sha256"] == new["simulator_sha256"] and
                base["config_sha256"]["config.toml"] == new["config_sha256"]["config.toml"] and
                base["config_sha256"]["simulation.yaml"] == new["config_sha256"]["simulation.yaml"],
                f"Unlike local conditions for the frozen comparison: {backend}")
        comparisons[backend] = {
            scene: {"baseline_best_dps": score, "candidate_best_dps": new["best_of_two_dps"][scene],
                    "change_percent": 100 * (new["best_of_two_dps"][scene] / score - 1)}
            for scene, score in base["best_of_two_dps"].items()
        }

    candidate_version = digest(repo / "build/training")
    candidate_tracking = digest(repo / "configs/lesson05_tracking.yaml")
    current = {"opencv": {}, "hybrid": {}}
    for name, session in sessions.items():
        if session["training_sha256"] != candidate_version:
            continue
        for scene, scores in session["attempts"].items():
            if scene == "static":
                event = "near_static" if session["longitudinal_distance_m"] == LOCAL_DISTANCES["near"] else "far_static"
                require(session["longitudinal_distance_m"] in (LOCAL_DISTANCES["near"], LOCAL_DISTANCES["far"]),
                        f"Unexpected distance for a static session: {name}")
            elif math.isclose(session["longitudinal_distance_m"], LOCAL_DISTANCES["motion"]):
                event = scene
            else:
                continue
            require(event not in current[session["backend"]], f"Multiple candidate sessions for {event}: {name}")
            current[session["backend"]][event] = {"session": name, "attempts": len(scores),
                                                "matches_current_tracking": session["config_sha256"]["tracking_config.yaml"]
                                                == candidate_tracking,
                                                "local_best_of_two_dps": session["best_of_two_dps"][scene]}
    for events in current.values():
        for event in ("near_static", "far_static", "translation", "rotation"):
            events.setdefault(event, None)
    return {"sessions": sessions, "candidate_coverage": current, "motion_comparisons": comparisons,
            "official_normalized_score": None}


def verify_deliveries(repo, week3):
    submission = repo / "submission"
    week4 = submission / "lesson04_ready"
    week5 = submission / "week05/final_20261121"
    counts = {}
    for folder in (week4, week5):
        files = load(folder / "manifest.json")["files"]
        entries = files if isinstance(files, dict) else {entry["path"]: entry for entry in files}
        for name, item in entries.items():
            path = folder / name
            require(path.stat().st_size == item["bytes"] and digest(path) == item["sha256"],
                    f"Submission hash mismatch: {path}")
        counts[folder.name] = len(entries)
    with ZipFile(week4 / "lesson04_code.zip") as archive:
        require(archive.testzip() is None, "Week 4 source archive failed CRC verification")
    improved = week3 / "03_improved_pose"
    weight_checks = load(improved / "verification.json")
    for name in ("best.pt", "last.pt"):
        require(digest(improved / "weights" / name) == weight_checks[name]["sha256"],
                f"Weight hash mismatch: {name}")
    for name in ("inference/inference_visualization.png", "curves/loss_curve.png", "curves/map_curve.png"):
        require(cv2.imread(str(improved / name)) is not None, f"Missing or unreadable image: {name}")
    videos = {}
    for path in (submission / "week2_io_demo_paste.mp4", week3 / "01_recording/armor_tracking_demo.mp4",
                 week4 / "lesson04_demo.mp4", week5 / "static_target.mp4", week5 / "moving_target.mp4"):
        capture = cv2.VideoCapture(str(path))
        try:
            require(capture.isOpened(), f"Cannot open course video: {path}")
            total = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
            fps = float(capture.get(cv2.CAP_PROP_FPS))
            decoded = sum(iter(lambda: capture.grab(), False))
            require(total == decoded and decoded > 0 and fps > 0, f"Incomplete video: {path}")
            videos[str(path)] = {"frames": decoded, "seconds": round(decoded / fps, 3), "sha256": digest(path)}
        finally:
            capture.release()
    return {"manifest_files_verified": counts, "videos": videos, "week3_weights_verified": ["best.pt", "last.pt"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repo", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--assessment", type=Path, required=True)
    parser.add_argument("--week3", type=Path, required=True)
    parser.add_argument("--archived-bench", type=Path)
    parser.add_argument("--round7", type=Path, help="Also verify the archived Round 7 matrix")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = {"historical_assessment": verify_assessment(args.assessment.resolve(), args.repo.resolve(),
                                                        args.archived_bench and args.archived_bench.resolve()),
              "coursework": verify_deliveries(args.repo.resolve(), args.week3.resolve())}
    if args.round7 is not None:
        report["round7"] = verify_round7(args.round7.resolve(), args.repo.resolve())
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("x") as output:
        json.dump(report, output, indent=2, ensure_ascii=False)
        output.write("\n")


if __name__ == "__main__":
    main()
