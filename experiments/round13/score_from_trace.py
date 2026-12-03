"""用 hits.jsonl + run.json 的按键时刻离线复算计分（面板 F9 导出失败时的备用）。

hits.jsonl 的 t 是仿真器 fixed_time（从仿真启动算起），run.json 的按键时刻是
time.monotonic()。两者的偏移用"第一发"对齐：训练程序第一次 shoot_request 的
aim.jsonl 时刻 与 第一条 launch 的 trace 时刻之差。
"""
import json
import sys


def actions_windows(run):
    windows = {}
    for action in run.get("actions", []):
        purpose = action.get("purpose", "")
        if purpose.startswith("clear window"):
            windows.setdefault(purpose.split("(")[1].rstrip(")"), {})["clear"] = action["t"]
        elif purpose.startswith("start scored window"):
            windows.setdefault(purpose.split("(")[1].rstrip(")"), {})["start"] = action["t"]
        elif purpose.startswith("stop scored window"):
            windows.setdefault(purpose.split("(")[1].rstrip(")"), {})["stop"] = action["t"]
    return windows


def clock_offset(run_dir, launches):
    first_launch = min((s["t"] for s in launches.values()), default=None)
    first_shoot = None
    try:
        for line in open(run_dir + "/aim.jsonl"):
            try:
                record = json.loads(line)
            except Exception:
                continue
            if record.get("shoot_request"):
                first_shoot = record["t"]
                break
    except FileNotFoundError:
        return 0.0
    if first_launch is None or first_shoot is None:
        return 0.0
    return first_shoot - first_launch


def main(run_dir, run_json_path=None, damage=10.0):
    run = json.load(open(run_json_path or (run_dir + "/run.json")))
    windows = actions_windows(run)
    launches, impacts = {}, {}
    for line in open(run_dir + "/hits.jsonl"):
        try:
            record = json.loads(line)
        except Exception:
            continue
        if record.get("event") == "launch":
            launches[record["shot_id"]] = record
        elif record.get("event") == "impact":
            impacts[record["shot_id"]] = record
    offset = clock_offset(run_dir, launches)
    print("clock offset (monotonic - sim fixed_time) = %.3f s" % offset)
    print("%-14s %6s %6s %8s %8s %8s" % ("window", "shots", "hits", "acc%", "dps", "secs"))
    for name in sorted(windows):
        w = windows[name]
        if "start" not in w or "stop" not in w:
            continue
        start = w["start"] + 0.05
        stop = w["stop"] - 0.05
        # 只统计"目标槽位"匹配的发射：F6 没生效时 bench 仍按场景名记窗口，
        # 但实际打在别的靶上（踩过：rotation_1 窗口里 99% 命中的是静止靶）。
        slot = {"static": 0, "translation": 1, "rotation": 2}.get(name.split("_")[0])
        shots = [s for s in launches.values()
                 if start <= s["t"] + offset <= stop
                 and (slot is None or s.get("selected") == slot)]
        hits = 0
        kinds = {}
        for shot in shots:
            impact = impacts.get(shot["shot_id"])
            inside = impact and start <= impact["t"] + offset <= stop
            kind = impact["kind"] if inside else "MISS"
            kinds[kind] = kinds.get(kind, 0) + 1
            if kind == "Armor":
                hits += 1
        seconds = stop - start
        accuracy = 100.0 * hits / len(shots) if shots else 0.0
        print("%-14s %6d %6d %8.1f %8.2f %8.2f  %s" % (
            name, len(shots), hits, accuracy,
            damage * hits / seconds if seconds > 0 else 0.0, seconds, kinds))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None))
