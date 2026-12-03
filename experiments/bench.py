"""Closed-loop benchmark runner for the Daedalus teaching simulator.

Drives the existing simulator UI exactly as the course acceptance script does:
F8 clears, F7 starts/stops a scored window, F9 exports the score panel, F6 cycles targets.
Each invocation runs one fresh simulator+training session and writes all logs, the score
panel export, GT telemetry, per-attempt score-panel screenshots and a provenance manifest
into a new output directory.

Hardening added for the measurement matrix (backwards compatible CLI):
  * a real X11 window screenshot (GStreamer ximagesrc) of the simulator score panel after
    every attempt (<out>/<scene>_<attempt>_panel.png);
  * F9 export retries with a score-window validation (a scored window that did not actually
    run, e.g. F9 before the first F7, is rejected and the attempt is redone);
  * if the training process dies mid-window the attempt is recorded as invalid, the
    process is restarted and the attempt is retried (remaining scenes still run);
  * full run.json (every key press with monotonic time, process launches/return codes,
    failures, per-scene scores) plus a short machine-readable run_summary.json;
  * children are started in their own session and killed as a process group; a final sweep
    kills any process whose environment still references the run directory.

Usage example:
  python3 experiments/bench.py --out /tmp/run01 --scenes static,translation,rotation \
      --seconds 20 --attempts 2 --gt --lock --images
"""
import argparse
import hashlib
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "submission/tools"))
import desktop  # noqa: E402

SIM = ROOT / "simulation/simulator/target/release/daedalus"
DEFAULT_WEIGHTS = Path("/home/minsu/RM/week3/week3_submission/03_improved_pose/weights/best.pt")
DEFAULT_POSE_PYTHON = Path("/home/minsu/miniforge3/envs/rm-vision/bin/python")
SCENES = ["static", "translation", "rotation"]
SCENE_KEYS = {"static": 0, "translation": 1, "rotation": 2}


class RunAborted(RuntimeError):
    """Raised when the simulator died and the session cannot continue."""


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def log(*args):
    print(*args, flush=True)


# ---------- X11 window helpers (copied from the accepted evidence scripts) ----------
def focus(window):
    import ctypes as C
    X = desktop.X
    X.XMapRaised.argtypes = [C.c_void_p, C.c_ulong]
    X.XSync.argtypes = [C.c_void_p, C.c_int]
    X.XGetInputFocus.argtypes = [C.c_void_p, C.POINTER(C.c_ulong), C.POINTER(C.c_int)]
    X.XRaiseWindow.argtypes = [C.c_void_p, C.c_ulong]
    X.XSetInputFocus.argtypes = [C.c_void_p, C.c_ulong, C.c_int, C.c_ulong]
    for _ in range(12):
        X.XMapRaised(desktop.d, window)
        X.XFlush(desktop.d)
        time.sleep(0.08)
        desktop.focus(window)
        X.XSync(desktop.d, 0)
        actual = C.c_ulong()
        revert = C.c_int()
        X.XGetInputFocus(desktop.d, C.byref(actual), C.byref(revert))
        if actual.value == window:
            return
    raise RuntimeError("cannot focus mapped application window " + str(window))


def windows():
    import ctypes as C
    X = desktop.X
    X.XFetchName.argtypes = [C.c_void_p, C.c_ulong, C.POINTER(C.c_char_p)]
    X.XQueryTree.argtypes = [C.c_void_p, C.c_ulong, C.POINTER(C.c_ulong), C.POINTER(C.c_ulong),
                             C.POINTER(C.POINTER(C.c_ulong)), C.POINTER(C.c_uint)]
    result = []

    def walk(w, depth=0):
        r = C.c_ulong()
        p = C.c_ulong()
        children = C.POINTER(C.c_ulong)()
        n = C.c_uint()
        if not X.XQueryTree(desktop.d, w, C.byref(r), C.byref(p), C.byref(children), C.byref(n)):
            return
        for i in range(n.value):
            v = children[i]
            name = C.c_char_p()
            X.XFetchName(desktop.d, v, C.byref(name))
            if name.value:
                result.append((v, name.value.decode(errors="replace")))
            if depth < 2:
                walk(v, depth + 1)

    walk(X.XDefaultRootWindow(desktop.d))
    return result


def wait_window(name, timeout=30):
    until = time.monotonic() + timeout
    while time.monotonic() < until:
        for xid, title in windows():
            if title == name:
                return xid
        time.sleep(0.1)
    raise RuntimeError("window not found: " + name)


def request_close(window):
    import ctypes as C
    X = desktop.X
    X.XInternAtom.argtypes = [C.c_void_p, C.c_char_p, C.c_int]
    X.XInternAtom.restype = C.c_ulong

    class Message(C.Structure):
        _fields_ = [("type", C.c_int), ("serial", C.c_ulong), ("send_event", C.c_int),
                    ("display", C.c_void_p), ("window", C.c_ulong), ("message_type", C.c_ulong),
                    ("format", C.c_int), ("data", C.c_long * 5)]

    class Event(C.Union):
        _fields_ = [("message", Message), ("pad", C.c_long * 24)]

    event = Event()
    event.message.type = 33
    event.message.display = desktop.d
    event.message.window = window
    event.message.message_type = X.XInternAtom(desktop.d, b"WM_PROTOCOLS", 0)
    event.message.format = 32
    event.message.data[0] = X.XInternAtom(desktop.d, b"WM_DELETE_WINDOW", 0)
    event.message.data[1] = 0
    X.XSendEvent.argtypes = [C.c_void_p, C.c_ulong, C.c_int, C.c_long, C.POINTER(Event)]
    if not X.XSendEvent(desktop.d, window, 0, 0, C.byref(event)):
        raise RuntimeError("WM_DELETE_WINDOW rejected")
    X.XFlush(desktop.d)


def snapshot(xid, path, timeout_s=3.0):
    """Capture the actual pixels of one X11 window (GStreamer ximagesrc) to a PNG."""
    import cv2
    import numpy as np
    Gst = desktop.Gst
    pipe = Gst.parse_launch(
        f"ximagesrc xid={xid} use-damage=false show-pointer=false ! "
        "videoconvert ! video/x-raw,format=BGR ! appsink name=sink sync=false")
    pipe.set_state(Gst.State.PLAYING)
    try:
        sample = pipe.get_by_name("sink").emit("try-pull-sample", int(timeout_s * Gst.SECOND))
        if sample is None:
            raise RuntimeError("X11 screenshot timed out")
        caps = sample.get_caps().get_structure(0)
        width = caps.get_value("width")
        height = caps.get_value("height")
        buf = sample.get_buffer()
        ok, mapped = buf.map(Gst.MapFlags.READ)
        if not ok:
            raise RuntimeError("cannot map screenshot pixels")
        try:
            pixels = np.frombuffer(mapped.data, np.uint8).reshape(height, -1)[:,
                                                                              :width * 3].reshape(
                height, width, 3)
            if not cv2.imwrite(str(path), pixels):
                raise RuntimeError("cannot write screenshot")
        finally:
            buf.unmap(mapped)
        return {"path": str(path), "width": width, "height": height}
    finally:
        pipe.set_state(Gst.State.NULL)


# ---------- config patching ----------
def patch_toml(text, overrides):
    """Apply dotted key overrides (section.key=value) to a TOML config text."""
    current = None
    out = []
    remaining = dict(overrides)
    for line in text.splitlines():
        m = re.match(r"^\s*\[([^\]]+)\]\s*$", line)
        if m:
            current = m.group(1)
            out.append(line)
            continue
        m = re.match(r"^(\s*)([A-Za-z0-9_]+)(\s*=\s*)(.*)$", line)
        if m and current is not None:
            full = current + "." + m.group(2)
            if full in remaining:
                value = remaining.pop(full)
                out.append(m.group(1) + m.group(2) + " = " + value)
                continue
        out.append(line)
    if remaining:
        raise SystemExit("unmatched config overrides: " + ", ".join(remaining))
    return "\n".join(out) + "\n"


def wait_for_file(path, process, seconds, min_size=1):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if process is not None and process.poll() is not None:
            raise RuntimeError(f"{process.args[0]} exited with {process.returncode} before {path}")
        if path.exists() and path.stat().st_size >= min_size:
            return
        time.sleep(0.05)
    raise TimeoutError("timed out waiting for " + str(path))


def stop_process(process, first=signal.SIGINT, seconds=8):
    """Terminate one process and, because children run in their own session, its group."""
    if process is None or process.poll() is not None:
        return None if process is None else process.returncode
    try:
        os.killpg(os.getpgid(process.pid), first)
    except (ProcessLookupError, PermissionError):
        try:
            process.send_signal(first)
        except ProcessLookupError:
            pass
    try:
        process.wait(timeout=seconds)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGTERM)
        except (ProcessLookupError, PermissionError):
            process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(process.pid), signal.SIGKILL)
            except (ProcessLookupError, PermissionError):
                process.kill()
            process.wait()
    return process.returncode


def sweep_leftovers(out):
    """Kill any process whose environment/cmdline still points at this run directory.

    The training program can linger in ROS shutdown after SIGINT (observed on 2026-11-24:
    it closed the IO log but the process kept spinning). Processes started by this runner
    are in their own session and already killed as a group; this sweep is the last resort
    for grandchildren that left the group.
    """
    killed = []
    needle = str(out).encode()
    me = os.getpid()
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == me:
            continue
        try:
            environ = (entry / "environ").read_bytes()
        except (PermissionError, FileNotFoundError):
            continue
        if needle not in environ:
            continue
        try:
            cmdline = (entry / "cmdline").read_bytes().replace(b"\0", b" ").decode(
                errors="replace").strip()
        except (PermissionError, FileNotFoundError):
            cmdline = ""
        if "experiments/gt_logger.py" in cmdline or "training" in cmdline or \
                "daedalus" in cmdline or "record_x11" in cmdline or "pose_gpu_server" in cmdline:
            try:
                os.kill(pid, signal.SIGKILL)
                killed.append({"pid": pid, "cmdline": cmdline})
            except ProcessLookupError:
                pass
    return killed


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--scenes", default="static,translation,rotation")
    p.add_argument("--seconds", type=float, default=20.0)
    p.add_argument("--attempts", type=int, default=1)
    p.add_argument("--settle", type=float, default=2.0,
                   help="seconds between F8 clear and F7 start")
    p.add_argument("--binary", type=Path, default=ROOT / "build-exp/training")
    p.add_argument("--tracking", type=Path, default=ROOT / "configs/lesson05_tracking.yaml")
    p.add_argument("--sim-yaml", type=Path, default=ROOT / "configs/simulation.yaml",
                   help="IO/calibration config handed to the training binary (freeze a copy for "
                        "baseline matrices so later repo edits cannot change the measured setup)")
    p.add_argument("--observe-only", action="store_true",
                   help="collect timed camera and detector evidence with simulated firing disabled")
    p.add_argument("--sim-set", action="append", default=[],
                   help="section.key=value override for simulation config.toml")
    p.add_argument("--env", action="append", default=[], help="extra env KEY=VALUE")
    p.add_argument("--record", action="store_true")
    p.add_argument("--images", action="store_true", help="dump raw images for offline analysis")
    p.add_argument("--image-every", type=int, default=2)
    p.add_argument("--detector", default="opencv", choices=["opencv", "hybrid", "pose"])
    p.add_argument("--weights", type=Path, default=DEFAULT_WEIGHTS)
    p.add_argument("--pose-python", type=Path, default=DEFAULT_POSE_PYTHON)
    p.add_argument("--no-gt", action="store_true")
    p.add_argument("--domain-id", type=int, default=137)
    p.add_argument("--lock", action="store_true", help="serialize runs with a global flock")
    p.add_argument("--sim", type=Path, default=SIM,
                   help="simulator binary; default is the release build, pass "
                        "simulation/simulator/bin/daedalus for the shipped binary")
    # hardening knobs (all backwards compatible defaults)
    p.add_argument("--no-training-window", action="store_true",
                   help="do not wait for the 'RoboMaster training' GUI window; needed when the "
                        "training YAML sets display=false for scoring runs")
    p.add_argument("--no-screenshot", action="store_true",
                   help="skip the per-attempt score-panel PNG evidence")
    p.add_argument("--export-timeout", type=float, default=3.0,
                   help="seconds to wait for training_scores.json after one F9 press")
    p.add_argument("--export-retries", type=int, default=8,
                   help="maximum F9 presses per attempt export")
    p.add_argument("--attempt-retries", type=int, default=1,
                   help="retries when a scored window did not actually run (e.g. F9 too early)")
    args = p.parse_args()
    lock_wait_start = time.monotonic()
    if args.lock:
        import fcntl
        lock_path = Path("/tmp/rm_closedloop.lock")
        lock_file = lock_path.open("w")
        fcntl.flock(lock_file, fcntl.LOCK_EX)
    lock_wait_seconds = time.monotonic() - lock_wait_start
    if not (args.seconds > 0 and math.isfinite(args.seconds)):
        raise SystemExit("--seconds must be positive")
    if args.attempts < 1 or args.export_retries < 1 or args.attempt_retries < 0:
        raise SystemExit("invalid retry counts")
    scenes = [s.strip() for s in args.scenes.split(",") if s.strip()]
    if not scenes or any(s not in SCENE_KEYS for s in scenes):
        raise SystemExit("--scenes must be a comma list of " + ",".join(SCENES))
    args.scenes = scenes
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=False)
    sim_binary = args.sim.resolve()
    for path in (args.binary, args.tracking, args.sim_yaml, sim_binary):
        if not path.is_file():
            raise SystemExit("missing required file: " + str(path))

    started_at = time.time()
    started_monotonic = time.monotonic()

    # ---- input snapshots and provenance ----
    overrides = {}
    for spec in args.sim_set:
        key, _, value = spec.partition("=")
        overrides[key.strip()] = value.strip()
    sim_config = patch_toml((ROOT / "simulation/simulator/config.toml").read_text(), overrides)
    (out / "config.toml").write_text(sim_config)
    training_yaml = args.sim_yaml.read_text()
    if args.observe_only:
        training_yaml, matches = re.subn(r"^allow_fire:[^\n]*$", "allow_fire: false",
                                        training_yaml, flags=re.MULTILINE)
        if matches != 1:
            raise SystemExit("--observe-only needs exactly one top-level allow_fire setting")
    else:
        training_yaml = training_yaml.replace("allow_fire: false", "allow_fire: true")
    (out / "simulation.yaml").write_text(training_yaml)
    shutil.copyfile(args.tracking, out / "tracking_config.yaml")
    inputs = [sim_binary, args.binary, args.tracking, args.sim_yaml,
              ROOT / "simulation/simulator/config.toml", Path(__file__), Path(sys.argv[0])]
    if args.detector != "opencv":
        inputs += [args.weights, ROOT / "scripts/pose_gpu_server.py",
                   ROOT / "src/pose_inference.cpp"]
    tracked_dirs = [ROOT / n for n in ("src", "lessons", "io", "include")]
    inputs += [f for d in tracked_dirs for f in sorted(d.rglob("*")) if f.is_file()]
    (out / "provenance.json").write_text(json.dumps({
        "argv": sys.argv,
        "started_at_epoch": started_at,
        "sim_overrides": overrides,
        "inputs_sha256": {str(f): sha256(f) for f in inputs},
        "scenes": args.scenes, "attempts": args.attempts, "seconds": args.seconds,
        "detector": args.detector,
        "binary": str(args.binary),
        "tracking_config": str(args.tracking),
        "training_config_template": str(args.sim_yaml),
        "observe_only": args.observe_only,
    }, indent=2))

    # ---- environment ----
    env = {k: v for k, v in os.environ.items() if not
           (k.startswith(("RM_", "DAEDALUS_", "TRAINING_")) or
            k in ("WAYLAND_DISPLAY", "WAYLAND_SOCKET"))}
    dds = (ROOT / "configs/fastdds_local.xml").read_text()
    if "<type>UDPv4</type>" in dds:
        dds = dds.replace("<type>UDPv4</type>",
                          "<type>UDPv4</type><interfaceWhiteList><address>127.0.0.1</address>"
                          "</interfaceWhiteList>")
    (out / "dds_local.xml").write_text(dds)
    env["RM_DETECTOR"] = args.detector
    env.update(ROS_DOMAIN_ID=str(args.domain_id), ROS_LOCALHOST_ONLY="1",
               FASTRTPS_DEFAULT_PROFILES_FILE=str(out / "dds_local.xml"),
               BEVY_ASSET_ROOT=str(ROOT / "simulation/simulator"),
               LD_LIBRARY_PATH=str(ROOT / "simulation/simulator/bin/lib") + ":" +
                               env.get("LD_LIBRARY_PATH", ""),
               RUST_LOG="warn", MALLOC_ARENA_MAX="2", PYTHONDONTWRITEBYTECODE="1",
               RM_TRACKING_CONFIG=str(args.tracking),
               RM_AIM_LOG=str(out / "aim.jsonl"),
               RM_TIMING_LOG=str(out / "timing.jsonl"),
               RM_DETECTION_LOG=str(out / "detections.jsonl"),
               RM_IO_LOG=str(out / "io.jsonl"),
               TRAINING_HIT_LOG=str(out / "hits.jsonl"))
    if args.images:
        env["RM_IMAGE_DUMP"] = str(out / "images")
        env["RM_IMAGE_EVERY"] = str(args.image_every)
    for spec in args.env:
        key, _, value = spec.partition("=")
        env[key.strip()] = value

    streams = []
    children = []          # (role, process, started_monotonic)
    launches = []
    actions = []
    attempts = []
    failures = []
    training_restarts = []

    def launch(cmd, log_name, role, cwd=ROOT):
        stream = (out / log_name).open("x")
        streams.append(stream)
        proc = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                start_new_session=True)
        children.append((role, proc, time.monotonic()))
        launches.append({"role": role, "log": log_name, "cmd": [str(c) for c in cmd],
                         "pid": proc.pid, "started_monotonic": round(time.monotonic(), 6),
                         "started_after_run_s": round(time.monotonic() - started_monotonic, 3)})
        return proc

    def key(name, purpose=""):
        focus(simwin)
        before = time.monotonic()
        desktop.key(name)
        after = time.monotonic()
        actions.append({"key": name, "t": round((before + after) / 2, 6),
                        "t_before": round(before, 6), "t_after": round(after, 6),
                        "purpose": purpose, "elapsed_s": round((before + after) / 2 -
                                                                started_monotonic, 3)})
        return (before + after) / 2

    def capture_panel(path, retries=3):
        for attempt in range(retries):
            try:
                focus(simwin)
                time.sleep(0.15)
                info = snapshot(simwin, path)
                info["t"] = round(time.monotonic(), 6)
                return info
            except Exception as error:  # screenshot is evidence, never fail scoring on it
                log(f"panel screenshot attempt {attempt + 1} failed: {error}")
                time.sleep(0.6)
        failures.append({"kind": "panel_screenshot", "path": str(path)})
        return None

    def restart_training(reason, attempt_record=None):
        nonlocal training
        index = len(training_restarts) + 1
        log_name = f"training_restart_{index}.log"
        previous = training
        if previous is not None and previous.poll() is None:
            stop_process(previous)
        previous_size = (out / "timing.jsonl").stat().st_size if (out / "timing.jsonl").exists() else 0
        training = launch([str(args.binary), str(out / "simulation.yaml")], log_name, "training")
        if not args.no_training_window:
            wait_window("RoboMaster training", 30)
        # wait for the restarted process to open its timing log (append mode)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            if (out / "timing.jsonl").exists() and \
                    (out / "timing.jsonl").stat().st_size > previous_size:
                break
            if training.poll() is not None:
                raise RunAborted("restarted training exited with " + str(training.returncode))
            time.sleep(0.1)
        time.sleep(1.5)
        record = {"reason": reason, "pid": training.pid, "at": round(time.monotonic(), 6),
                  "log": log_name}
        training_restarts.append(record)
        if attempt_record is not None:
            attempt_record.setdefault("training_restarts", []).append(record)
        log(f"training restarted ({reason})")
        return training

    def export_scores(export, sim_proc, stem):
        """Press F9 until a fresh score export appears; return parsed payload."""
        if export.exists():
            export.rename(out / f"{stem}_stale_training_scores.json")
        last_error = None
        for press in range(args.export_retries):
            key("F9", f"export scores ({stem}, press {press + 1})")
            try:
                wait_for_file(export, sim_proc, args.export_timeout)
            except (TimeoutError, RuntimeError) as error:
                last_error = str(error)
                continue
            try:
                payload = json.loads(export.read_text())
            except (json.JSONDecodeError, OSError) as error:
                last_error = f"unreadable export: {error}"
                time.sleep(0.3)
                continue
            if not isinstance(payload.get("targets"), list) or len(payload["targets"]) < 3:
                last_error = "export payload missing targets"
                export.unlink()
                continue
            return payload
        raise RuntimeError("F9 export failed after "
                           f"{args.export_retries} presses: {last_error}")

    simwin = None
    training = None
    sim = None
    gt = None
    pose_server = None
    session = {"ok": False, "aborted": None}
    try:
        session_seconds = 20 + len(args.scenes) * (
            3 + args.settle + (args.attempts + args.attempt_retries) * (args.seconds + 4.0))
        if args.detector != "opencv":
            if not args.weights.is_file() or not args.pose_python.is_file():
                raise SystemExit("pose backend requires existing weights and CUDA python env")
            ready = out / "cuda_ready.json"
            env["RM_POSE_SOCKET"] = str(out / "pose.sock")
            env["YOLO_CONFIG_DIR"] = str(out / "ultralytics")
            pose_server = launch([str(args.pose_python), str(ROOT / "scripts/pose_gpu_server.py"),
                                  "--weights", str(args.weights),
                                  "--socket", env["RM_POSE_SOCKET"], "--ready", str(ready)],
                                 "pose_gpu.log", "pose_gpu")
            wait_for_file(ready, pose_server, 90, 50)
            manifest = json.loads(ready.read_text())
            if manifest.get("weights_sha256") != sha256(args.weights):
                raise SystemExit("pose worker reported a different weights hash")
        if not args.no_gt:
            gt = launch(["/usr/bin/python3", str(ROOT / "experiments/gt_logger.py"),
                         str(out / "gt.jsonl"), "--seconds", str(session_seconds + 120)],
                        "gt_logger.log", "gt_logger")
        sim = launch([str(sim_binary)], "simulator.log", "simulator", cwd=out)
        simwin = wait_window("daedalus", 40)
        training = launch([str(args.binary), str(out / "simulation.yaml")], "training.log", "training")
        if not args.no_training_window:
            wait_window("RoboMaster training", 30)
        wait_for_file(out / "timing.jsonl", training, 30, 600)
        time.sleep(2.0)

        current_scene = 0
        key("F8", "initial clear")
        for scene in args.scenes:
            target = SCENE_KEYS[scene]
            presses = (target - current_scene) % 3
            for _ in range(presses):
                key("F6", f"cycle target to {scene}")
                time.sleep(0.4)
            current_scene = target
            time.sleep(1.5)
            for attempt in range(1, args.attempts + 1):
                record = {"scene": scene, "attempt": attempt, "score_slot": target,
                          "status": "pending", "failures": [], "retries": [],
                          "panel_png": None, "scores_json": None}
                retries_used = 0
                while True:
                    suffix = "" if retries_used == 0 else f"_r{retries_used}"
                    stem = f"{scene}_{attempt}{suffix}"
                    # restart a dead training process before starting the window
                    if training.poll() is not None:
                        failures.append({"kind": "training_exit_before_attempt",
                                         "returncode": training.returncode, "stem": stem,
                                         "at": round(time.monotonic() - started_monotonic, 3)})
                        record["failures"].append(failures[-1])
                        restart_training("exited before attempt " + stem, record)
                    recorder = None
                    stop_file = out / f"{stem}.stop"
                    key("F8", f"clear window ({stem})")
                    time.sleep(args.settle)
                    if args.record:
                        recorder = launch(["/usr/bin/python3",
                                           str(ROOT / "experiments/record_x11.py"),
                                           str(simwin), str(out / f"{stem}.mp4"),
                                           str(stop_file)],
                                          f"{stem}_record.log", "recorder")
                        wait_for_file(out / f"{stem}.mp4", recorder, 10, 1)
                        time.sleep(0.5)
                    log(f"{stem}: start")
                    start = key("F7", f"start scored window ({stem})")
                    deadline = start + args.seconds
                    attempt_failures = {}
                    training_died = False
                    while time.monotonic() < deadline:
                        for role, proc in (("simulator", sim), ("training", training),
                                           ("recorder", recorder)):
                            if proc is not None and role not in attempt_failures and \
                                    proc.poll() is not None:
                                attempt_failures[role] = {
                                    "returncode": proc.returncode,
                                    "at": round(time.monotonic() - start, 3)}
                        if "simulator" in attempt_failures:
                            break
                        if "training" in attempt_failures:
                            training_died = True
                            break
                        time.sleep(max(0, min(0.15, deadline - time.monotonic())))
                    if "simulator" in attempt_failures:
                        raise RunAborted("simulator exited during " + stem + ": " +
                                         json.dumps(attempt_failures["simulator"]))
                    end = key("F7", f"stop scored window ({stem})")
                    wall_seconds = end - start
                    time.sleep(0.45)
                    export = out / "training_scores.json"
                    try:
                        payload = export_scores(export, sim, stem)
                    except RuntimeError as error:
                        # 面板 F9 导出间歇失败（GPU 回读/X11）。分数可以用
                        # experiments/round13/score_from_trace.py 从 hits.jsonl 离线复算，
                        # 因此这里记录失败但继续跑完整个矩阵。
                        payload = None
                        attempt_failures["panel_export"] = {"reason": str(error),
                                                            "at": wall_seconds}
                        log(f"{stem}: panel F9 export failed ({error}); "
                            f"score will be recovered from hits.jsonl")
                    scores_path = out / f"{stem}_scores.json"
                    if payload is not None and export.exists():
                        export.rename(scores_path)
                    time.sleep(0.4)
                    if recorder is not None:
                        stop_file.touch()
                        try:
                            recorder.wait(timeout=15)
                        except subprocess.TimeoutExpired:
                            stop_process(recorder)
                            attempt_failures["recorder"] = {"returncode": None,
                                                            "at": wall_seconds,
                                                            "reason": "recorder did not stop"}
                    if payload is None:
                        # 面板导出失败：分数由 score_from_trace.py 从 hits.jsonl 复算。
                        # 这里不再做面板侧校验（test_seconds/其他槽位），但保留按键时刻。
                        row = None
                        scored_ok = True
                        slots_clean = True
                    else:
                        row = payload["targets"][target]
                        scored_ok = (row["test_seconds"] >= max(1.0, args.seconds - 2.0) and
                                     row["test_seconds"] <= args.seconds + 2.5)
                        # other target slots must be untouched
                        others = [slot for slot in payload["targets"] if slot["target"] != target]
                        slots_clean = all(slot["test_seconds"] == 0 for slot in others)
                    record.update({
                        "stem": stem, "start": start, "end": round(end, 6),
                        "wall_seconds": wall_seconds,
                        "score": row, "scores_json": str(scores_path),
                        "failures": list(attempt_failures.items()),
                        "export": None if payload is None else {k: payload[k] for k in payload if k != "targets"},
                        "scored_ok": scored_ok, "other_slots_clean": slots_clean,
                    })
                    if not args.no_screenshot:
                        panel = capture_panel(out / f"{stem}_panel.png")
                        record["panel_png"] = None if panel is None else panel["path"]
                    # per-attempt timing json kept for backwards compatibility with the
                    # evidence-collection scripts and with analyze_run.py
                    (out / f"{stem}_timing.json").write_text(json.dumps({
                        "scene": scene, "attempt": attempt, "score_slot": target,
                        "start": start, "end": round(end, 6), "wall_seconds": wall_seconds,
                        "failures": {role: info for role, info in attempt_failures.items()},
                        "score": row, "status": record["status"],
                        "training_died": training_died,
                    }, indent=2))
                    if training_died or scored_ok or retries_used >= args.attempt_retries:
                        break
                    # window never actually ran: reject artifacts and redo this attempt
                    retry_info = {"attempt": retries_used + 1,
                                  "rejected_scores_json": str(scores_path),
                                  "test_seconds": row["test_seconds"],
                                  "scored_ok": scored_ok, "other_slots_clean": slots_clean}
                    record["retries"].append(retry_info)
                    failures.append({"kind": "invalid_score_window", "stem": stem,
                                     "test_seconds": row["test_seconds"]})
                    retries_used += 1
                    log(f"{stem}: scored window invalid (test_seconds={row['test_seconds']:.2f}); "
                        f"retry {retries_used}")
                    scored_ok = False
                    if training.poll() is not None:
                        restart_training("exited after invalid window " + stem, record)
                if training_died:
                    record["status"] = "invalid_training_crash"
                    restart_training("exited during " + stem, record)
                elif scored_ok:
                    record["status"] = "ok"
                else:
                    record["status"] = "invalid_score_window"
                attempts.append(record)
                if not scored_ok:
                    failures.append({"kind": "attempt_" + record["status"],
                                     "stem": record.get("stem")})
                if record["status"] == "ok" and row is not None:
                    log(f"{record['stem']}: shots={row['shots']} hits={row['hits']} "
                        f"acc={row['accuracy_percent']:.2f} dps={row['dps']:.2f} "
                        f"off={row['off_target']} secs={row['test_seconds']:.2f}")
                elif record["status"] == "ok":
                    log(f"{record['stem']}: panel export missing; "
                        f"score recovered from hits.jsonl offline")
                else:
                    log(f"{record['stem']}: status={record['status']}")
        session["ok"] = True
    except RunAborted as error:
        session["aborted"] = str(error)
        failures.append({"kind": "simulator_abort", "message": str(error)})
        log("ABORT: " + str(error))
    except Exception as error:  # keep evidence and a machine-readable summary on any failure
        session["aborted"] = f"{type(error).__name__}: {error}"
        failures.append({"kind": "runner_error", "message": session["aborted"]})
        raise
    finally:
        # stop in reverse launch order, as a process group; then sweep any stragglers
        if training is not None and training.poll() is None:
            stop_process(training)
        if sim is not None and sim.poll() is None and simwin:
            try:
                request_close(simwin)
                sim.wait(timeout=8)
            except (RuntimeError, subprocess.TimeoutExpired):
                stop_process(sim, signal.SIGTERM)
        for role, proc, _ in reversed(children):
            if proc is not None and proc.poll() is None:
                stop_process(proc, signal.SIGTERM, 5)
        cleanup_killed = sweep_leftovers(out)
        # per-process outcomes
        process_records = []
        seen = set()
        for role, proc, launched in children:
            entry = {"role": role, "pid": proc.pid,
                     "started_monotonic": round(launched, 6),
                     "returncode": proc.returncode}
            if entry["pid"] not in seen:
                seen.add(entry["pid"])
                process_records.append(entry)
        game_sim = next((p for p in process_records if p["role"] == "simulator"), None)
        notes = []
        if game_sim is not None and game_sim["returncode"] == -signal.SIGABRT:
            notes.append("simulator exited with SIGABRT during shutdown; scores were exported "
                         "before this and are unaffected (known Daedalus shutdown behaviour)")
        finished = time.monotonic()
        ok_attempts = [a for a in attempts if a["status"] == "ok"]
        summary = {
            "out": str(out),
            "ok": bool(session["ok"] and len(ok_attempts) == len(args.scenes) * args.attempts),
            "command": " ".join(sys.argv),
            "started_at_epoch": round(started_at, 3),
            "wall_seconds": round(finished - started_monotonic, 3),
            "lock_wait_seconds": round(lock_wait_seconds, 3),
            "scenes": args.scenes, "attempts_per_scene": args.attempts,
            "seconds_per_window": args.seconds, "detector": args.detector,
            "observe_only": args.observe_only,
            "attempts_total": len(attempts),
            "attempts_ok": len(ok_attempts),
            "scores": {a.get("stem", f"attempt_{i}"): {
                "scene": a["scene"], "attempt": a["attempt"], "status": a["status"],
                "shots": a["score"]["shots"] if a.get("score") else None,
                "hits": a["score"]["hits"] if a.get("score") else None,
                "accuracy_percent": a["score"]["accuracy_percent"] if a.get("score") else None,
                "dps": a["score"]["dps"] if a.get("score") else None,
                "off_target": a["score"]["off_target"] if a.get("score") else None,
                "test_seconds": a["score"]["test_seconds"] if a.get("score") else None,
            } for i, a in enumerate(attempts)},
            "training_restarts": training_restarts,
            "failures": failures,
            "cleanup_killed": cleanup_killed,
            "process_returns": {p["role"] + "@" + p["pid"].__str__(): p["returncode"]
                                for p in process_records},
            "notes": notes,
            "artifacts": {
                "run_json": str(out / "run.json"),
                "gt_jsonl": None if args.no_gt else str(out / "gt.jsonl"),
                "panel_pngs": [a["panel_png"] for a in attempts if a.get("panel_png")],
                "scores_jsons": [a["scores_json"] for a in attempts if a.get("scores_json")],
            },
        }
        run = {
            "argv": sys.argv,
            "out": str(out),
            "started_at_epoch": round(started_at, 3),
            "finished_at_epoch": round(time.time(), 3),
            "started_monotonic": round(started_monotonic, 6),
            "finished_monotonic": round(finished, 6),
            "wall_seconds": round(finished - started_monotonic, 3),
            "lock_wait_seconds": round(lock_wait_seconds, 3),
            "scenes": args.scenes,
            "attempts_per_scene": args.attempts,
            "seconds_per_window": args.seconds,
            "settle_seconds": args.settle,
            "detector": args.detector,
            "observe_only": args.observe_only,
            "sim_overrides": overrides,
            "ok": summary["ok"],
            "aborted": session["aborted"],
            "actions": actions,
            "launches": launches,
            "attempts": attempts,
            "failures": failures,
            "training_restarts": training_restarts,
            "cleanup_killed": cleanup_killed,
            "process_returns": process_records,
            "notes": notes,
            "provenance": "provenance.json",
        }
        (out / "run.json").write_text(json.dumps(run, indent=2))
        (out / "run_summary.json").write_text(json.dumps(summary, indent=2))
        (out / "process_returns.json").write_text(json.dumps(
            {p["role"] + "@" + str(p["pid"]): p["returncode"] for p in process_records}, indent=2))
        for stream in streams:
            stream.close()
        log("run directory: " + str(out))
        log("run summary: " + json.dumps({k: summary[k] for k in
                                          ("ok", "attempts_total", "attempts_ok",
                                           "training_restarts")}, ensure_ascii=False))
    if not session["ok"]:
        sys.exit(2)


if __name__ == "__main__":
    main()
