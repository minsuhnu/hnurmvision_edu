"""Measure Daedalus camera reception, interruption recovery and clean exit using ROS2 subscriptions only."""

import argparse
import hashlib
import json
import os
import re
import signal
import statistics
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path


def simulator_config(source):
    pattern = r"(?ms)(^\[power_rune\][^\[]*?^auto_aim_enabled\s*=\s*)(?:true|false)\b"
    config, count = re.subn(pattern, r"\g<1>false", source.read_text())
    if count != 1:
        raise ValueError(f"Expected one power_rune.auto_aim_enabled setting in {source}")
    return config


def simulator_window(operation, ids=(), pid=None):
    # GStreamer and the ROS2 client libraries cannot reliably coexist in this Python process.
    helper = r"""
import json
import sys
import re
import subprocess
from bench import desktop, request_close, windows
if not desktop.d:
    raise SystemExit('No running X11 desktop')
pid = int(sys.argv[2])
ignored = set(map(int, sys.argv[3:]))
matches = [xid for xid, name in windows() if name == 'daedalus' and xid not in ignored]
if pid:
    owned = []
    for xid in matches:
        result = subprocess.run(['xprop', '-id', hex(xid), '_NET_WM_PID'], capture_output=True, text=True)
        match = re.search(r'=\s*(\d+)\s*$', result.stdout)
        if match and int(match[1]) == pid:
            owned.append(xid)
    matches = owned
if sys.argv[1] == 'close' and len(matches) == 1:
    request_close(matches[0])
print(json.dumps(matches))
"""
    command = [sys.executable, "-c", helper, operation, str(pid or 0), *map(str, ids)]
    try:
        return json.loads(subprocess.check_output(command, cwd=Path(__file__).resolve().parent,
                                                  text=True, timeout=4))
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as error:
        raise RuntimeError(f"X11 helper failed: {error}") from error


def write_transport(source, destination, transport):
    tree = ET.parse(source)
    namespace = {"p": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    ET.register_namespace("", namespace["p"])
    descriptors = tree.find("p:transport_descriptors", namespace)
    active = tree.find("p:participant/p:rtps/p:userTransports", namespace)
    if descriptors is None or active is None:
        raise ValueError(f"Missing transport configuration in {source}")
    for descriptor in list(descriptors):
        kind = descriptor.findtext("p:type", namespaces=namespace)
        if kind == "UDPv4":
            whitelist = ET.SubElement(descriptor, f"{{{namespace['p']}}}interfaceWhiteList")
            ET.SubElement(whitelist, f"{{{namespace['p']}}}address").text = "127.0.0.1"
        elif kind == "SHM" and transport == "udp":
            transport_id = descriptor.findtext("p:transport_id", namespaces=namespace)
            descriptors.remove(descriptor)
            for entry in list(active):
                if entry.text == transport_id:
                    active.remove(entry)
    tree.write(destination, encoding="utf-8", xml_declaration=True)


def frame_stats(frames):
    intervals = sorted(1000 * (b[0] - a[0]) for a, b in zip(frames, frames[1:]))
    ages = sorted(age for _, age in frames if age >= 0)
    return {
        "frames": len(frames),
        "rate_hz": round(1000 * len(intervals) / sum(intervals), 2) if intervals else None,
        "interval_ms_p95": round(statistics.quantiles(intervals, n=20, method="inclusive")[18], 2)
        if len(intervals) >= 2 else None,
        "message_age_ms_p95": round(statistics.quantiles(ages, n=20, method="inclusive")[18], 2)
        if len(ages) >= 2 else None,
    }


def run_round(args, run_dir, transport):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    run_dir.mkdir()
    source = args.repo / "simulation/simulator/config.toml"
    (run_dir / "config.toml").write_text(simulator_config(source))
    profile = run_dir / "dds.xml"
    write_transport(args.repo / "configs/fastdds_local.xml", profile, transport)
    env = {k: v for k, v in os.environ.items() if k not in ("WAYLAND_DISPLAY", "WAYLAND_SOCKET")
           and not k.startswith(("RM_", "TRAINING_", "DAEDALUS_"))}
    env.update(FASTRTPS_DEFAULT_PROFILES_FILE=str(profile), ROS_LOCALHOST_ONLY="1",
               ROS_DOMAIN_ID=str(args.domain), BEVY_ASSET_ROOT=str(source.parent),
               RUST_LOG="warn,daedalus::ros2::plugin=info",
               LD_LIBRARY_PATH=f"{source.parent / 'bin/lib'}:{env.get('LD_LIBRARY_PATH', '')}")
    os.environ.update({key: env[key] for key in (
        "FASTRTPS_DEFAULT_PROFILES_FILE", "ROS_LOCALHOST_ONLY", "ROS_DOMAIN_ID")})
    old_windows = simulator_window("list")
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    node = None
    process = None
    interrupted = False
    frames = []
    samples = []
    rejected = []
    invalid = 0
    stale = 0
    wrong_order = 0
    last_stamp = 0
    minimum_stamp = 0
    phase = "startup"
    info = {"transport": transport, "close_method": None,
            "config_sha256": hashlib.sha256((run_dir / "config.toml").read_bytes()).hexdigest(),
            "dds_profile_sha256": hashlib.sha256(profile.read_bytes()).hexdigest()}
    started = time.monotonic()

    def camera(message):
        nonlocal invalid, last_stamp, stale, wrong_order
        now = time.monotonic()
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        sample = {"phase": phase, "received_monotonic_s": now, "header_stamp_ns": stamp}
        if (message.encoding.lower() not in ("rgb8", "bgr8") or not message.width or not message.height
                or message.step < 3 * message.width or len(message.data) != message.step * message.height or not stamp):
            invalid += 1
            rejected.append(dict(sample, reason="invalid_image"))
            return
        if stamp < minimum_stamp:
            stale += 1
            rejected.append(dict(sample, reason="captured_before_resume"))
            return
        if stamp <= last_stamp:
            wrong_order += 1
            reason = "repeated_timestamp" if stamp == last_stamp else "older_timestamp"
            rejected.append(dict(sample, reason=reason, last_accepted_stamp_ns=last_stamp))
            return
        last_stamp = stamp
        age_ms = (node.get_clock().now().nanoseconds - stamp) / 1e6
        frames.append((now, age_ms))
        samples.append(dict(sample, age_ms=age_ms))

    def pump(seconds, stop=lambda: False):
        deadline = time.monotonic() + seconds
        while not stop() and time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError(f"Simulator exited during reception ({process.returncode})")
            executor.spin_once(timeout_sec=0.05)

    try:
        node = rclpy.create_node("camera_lifecycle_probe", context=context)
        executor.add_node(node)
        node.create_subscription(Image, "/image_raw", camera,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        command = [str(args.binary)]
        if args.observer_mode:
            command.append("--camera-observer")
        with (run_dir / "simulator.log").open("x") as log:
            process = subprocess.Popen(command, cwd=run_dir, env=env,
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        pump(25, lambda: bool(frames))
        if not frames:
            raise RuntimeError("No camera frame received after 25 s")
        info["first_frame_s"] = round(frames[0][0] - started, 3)
        frames.clear()
        phase = "before_interrupt"
        pump(args.seconds)
        info["before_interrupt"] = frame_stats(frames)
        if not frames:
            raise RuntimeError("Camera stopped during the first observation window")
        last_frame = frames[-1][0]
        process.send_signal(signal.SIGSTOP)
        interrupted = True
        frames.clear()
        phase = "paused"
        pump(args.pause)
        info["frames_during_pause"] = len(frames)
        frames.clear()
        resumed = time.monotonic()
        minimum_stamp = time.time_ns()
        phase = "after_interrupt"
        process.send_signal(signal.SIGCONT)
        interrupted = False
        pump(5, lambda: bool(frames))
        if not frames:
            raise RuntimeError("Camera did not resume within 5 s")
        info["resumed_first_frame_ms"] = round(1000 * (frames[0][0] - resumed), 1)
        info["observed_gap_ms"] = round(1000 * (frames[0][0] - last_frame), 1)
        pump(args.seconds)
        info["after_interrupt"] = frame_stats(frames)
    except (OSError, RuntimeError) as error:
        info["error"] = str(error)
    finally:
        close_started = time.monotonic()
        if process is not None and process.poll() is None:
            if interrupted:
                process.send_signal(signal.SIGCONT)
            try:
                if len(simulator_window("close", old_windows, process.pid)) == 1:
                    info["close_method"] = "window_close"
                    process.wait(timeout=6)
            except (RuntimeError, subprocess.TimeoutExpired):
                pass
            if process.poll() is None:
                info["close_method"] = "terminate"
                process.terminate()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    info["close_method"] = "kill"
                    process.kill()
                    process.wait()
        info["close_ms"] = round(1000 * (time.monotonic() - close_started), 1)
        info["returncode"] = process.returncode if process is not None else None
        info["invalid_frames"] = invalid
        info["pre_resume_frames_discarded"] = stale
        info["duplicate_or_out_of_order_frames"] = wrong_order
        if node is not None:
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        context.try_shutdown()
        (run_dir / "frames.jsonl").write_text("".join(json.dumps(row) + "\n" for row in samples))
        (run_dir / "rejected_frames.jsonl").write_text("".join(json.dumps(row) + "\n" for row in rejected))
        (run_dir / "result.json").write_text(json.dumps(info, indent=2) + "\n")
    return info


def positive_float(value):
    result = float(value)
    if not 0 < result < float("inf"):
        raise argparse.ArgumentTypeError("Must be a positive, finite number")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--repo", type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--observer-mode", action="store_true", help="Activate Daedalus --camera-observer")
    parser.add_argument("--seconds", type=positive_float, default=3.0)
    parser.add_argument("--pause", type=positive_float, default=1.0)
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--domain", type=int, default=182)
    parser.add_argument("--transports", nargs="+", choices=("mixed", "udp"), default=("mixed",))
    args = parser.parse_args()
    if args.repeats < 1 or not 0 <= args.domain <= 232 or len(set(args.transports)) != len(args.transports):
        parser.error("Use a positive repeat count, a valid ROS domain and unique transport names")
    args.repo = args.repo.resolve()
    args.binary = (args.binary or args.repo / "simulation/simulator/target/release/daedalus").resolve(strict=True)
    args.out = args.out.resolve()
    args.out.mkdir(parents=True, exist_ok=False)
    # Separate processes ensure Fast DDS reloads the profile before each cold launch.
    results = {}
    for attempt in range(1, args.repeats + 1):
        for transport in args.transports:
            name = f"{transport}_{attempt}"
            destination = args.out / name
            child = os.fork()
            if child == 0:
                result = run_round(args, destination, transport)
                os._exit(int(bool(result.get("error"))))
            _, status = os.waitpid(child, 0)
            output = destination / "result.json"
            results[name] = json.loads(output.read_text()) if output.is_file() else {"worker_status": status}
            print(name, json.dumps(results[name], ensure_ascii=False), flush=True)
    summary = {"binary_path": str(args.binary), "binary_sha256": hashlib.sha256(args.binary.read_bytes()).hexdigest(),
               "observer_mode": args.observer_mode, "window_s": args.seconds, "pause_s": args.pause,
               "results": results}
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return int(any("error" in result or result.get("returncode") != 0 or result.get("invalid_frames")
                   or not result.get("after_interrupt", {}).get("frames")
                   for result in results.values()))


if __name__ == "__main__":
    raise SystemExit(main())
