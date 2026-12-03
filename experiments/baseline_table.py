"""Merge per-run analyze_run.py summaries into one baseline matrix markdown/json.

Scans a baseline directory laid out as <baseline>/runs/*/summary.json (each produced by
experiments/analyze_run.py) and writes <baseline>/matrix.md + <baseline>/matrix.json.

Usage:
  python3 experiments/baseline_table.py experiments/baselines/20261124_2001
"""
import argparse
import json
import math
from pathlib import Path

SCENE_ORDER = ["static", "translation", "rotation"]


def fmt(value, digits=2):
    if value is None:
        return "-"
    if isinstance(value, float):
        return "-" if not math.isfinite(value) else format(value, "." + str(digits) + "f")
    return str(value)


def load_sessions(baseline):
    sessions = []
    for run in sorted((baseline / "runs").glob("*")):
        summary = run / "summary.json"
        if not summary.is_file():
            continue
        payload = json.loads(summary.read_text())
        meta = payload["run"]
        sessions.append({
            "name": run.name,
            "dir": str(run),
            "distance_m": meta.get("target_distance_m"),
            "detector": meta.get("detector"),
            "seconds": meta.get("seconds_per_window"),
            "attempts_per_scene": meta.get("attempts_per_scene"),
            "started_at": meta.get("provenance", {}).get("started_at_epoch"),
            "binary_sha": {Path(k).name: v for k, v in
                           (meta.get("provenance", {}).get("inputs_sha256") or {}).items()
                           if Path(k).name in ("training", "lesson05_tracking.yaml")},
            "ok": all(entry.get("status") == "ok" for entry in payload["attempts"]),
            "attempts": payload["attempts"],
            "aggregate": payload.get("aggregate") or {},
        })
    return sessions


def scene_rows(sessions, scene):
    rows = []
    for session in sessions:
        for entry in session["attempts"]:
            if entry["scene"] == scene:
                rows.append((session["name"], entry))
    return rows


def render(baseline, sessions):
    lines = []
    lines.append("# 基线矩阵：" + baseline.name)
    lines.append("")
    lines.append("每个 session 是一次独立的 bench.py 调用（新仿真器进程 + 新训练进程），"
                 "同一 session 内每场景 2 attempts；表内全部为闭环计分面板口径。")
    lines.append("")
    lines.append("## 0. session 清单")
    lines.append("")
    lines.append("| session | 距离 m | 检测后端 | 每窗口 s | attempts | 二进制/tracking sha256 | 状态 |")
    lines.append("|---|---|---|---|---|---|---|")
    for session in sessions:
        hashes = session["binary_sha"]
        short = {name: value[:12] for name, value in hashes.items()}
        lines.append("| " + " | ".join(str(x) for x in [
            session["name"], fmt(session["distance_m"], 1), session["detector"],
            fmt(session["seconds"], 0), session["attempts_per_scene"],
            json.dumps(short, ensure_ascii=False),
            "ok" if session["ok"] else "有非 ok attempt"]) + " |")
    lines.append("")

    lines.append("## 1. 每 attempt 明细")
    lines.append("")
    lines.append("| session | 场景 | # | shots | hits | acc% | DPS | 上界DPS | off | test_s | "
                 "launch/s | control% | observed% | shootreq% | TRACK% | can_fire% | "
                 "proc p50/p95 ms | age p50/p95 ms | launches |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for session in sessions:
        for entry in sorted(session["attempts"],
                            key=lambda e: (SCENE_ORDER.index(e["scene"])
                                           if e["scene"] in SCENE_ORDER else 9, e["attempt"])):
            score = entry.get("score") or {}
            coverage = entry.get("coverage") or {}
            processing = coverage.get("processing_ms") or {}
            age = coverage.get("age_ms") or {}
            phases = coverage.get("phase_percent") or {}
            lines.append("| " + " | ".join(str(x) for x in [
                session["name"], entry["scene"], entry["attempt"],
                score.get("shots", "-"), score.get("hits", "-"),
                fmt(score.get("accuracy_percent")), fmt(score.get("dps")),
                fmt(entry.get("upper_bound_dps"), 1),
                score.get("off_target", "-"), fmt(score.get("test_seconds"), 1),
                fmt(entry.get("launches_per_second"), 1),
                fmt(coverage.get("control_percent"), 1),
                fmt(coverage.get("observed_percent"), 1),
                fmt(coverage.get("shoot_request_percent"), 1),
                fmt(phases.get("TRACKING"), 1),
                fmt((entry.get("io") or {}).get("can_fire_percent"), 1),
                fmt(processing.get("p50"), 1) + "/" + fmt(processing.get("p90"), 1),
                fmt(age.get("p50"), 1) + "/" + fmt(age.get("p90"), 1),
                entry.get("launches_actual", "-")]) + " |")
    lines.append("")

    lines.append("## 2. 每场景汇总（跨 attempt / 跨 session 方差）")
    lines.append("")
    lines.append("| 场景 | session | attempts(ok) | DPS best / mean±std | acc% best / mean±std | "
                 "hits/shots | off |")
    lines.append("|---|---|---|---|---|---|")
    for scene in SCENE_ORDER:
        for session in sessions:
            aggregate = session["aggregate"].get(scene)
            if not aggregate:
                continue
            lines.append("| " + " | ".join(str(x) for x in [
                scene, session["name"], aggregate["attempts"],
                fmt(aggregate["dps_best"]) + " / " + fmt(aggregate["dps_mean"]) + "±"
                + fmt(aggregate["dps_std"]),
                fmt(aggregate["accuracy_best"]) + " / " + fmt(aggregate["accuracy_mean"]) + "±"
                + fmt(aggregate["accuracy_std"]),
                str(aggregate["hits_total"]) + "/" + str(aggregate["shots_total"]),
                aggregate["off_target_total"]]) + " |")
    lines.append("")

    lines.append("## 3. 场景跨 session 重复性（每 session 取该场景 best attempt）")
    lines.append("")
    lines.append("| 场景 | session 数 | DPS: 各 session best | DPS 跨 session mean±std | "
                 "acc%: 各 session best | acc 跨 session mean±std |")
    lines.append("|---|---|---|---|---|---|")
    for scene in SCENE_ORDER:
        bests_dps, bests_acc = [], []
        for session in sessions:
            entries = [entry for entry in session["attempts"]
                       if entry["scene"] == scene and entry.get("status") == "ok"]
            if not entries:
                continue
            bests_dps.append(max(entry["score"]["dps"] for entry in entries))
            bests_acc.append(max(entry["score"]["accuracy_percent"] for entry in entries))
        if not bests_dps:
            continue
        mean_dps = sum(bests_dps) / len(bests_dps)
        std_dps = math.sqrt(sum((x - mean_dps) ** 2 for x in bests_dps) / len(bests_dps))
        mean_acc = sum(bests_acc) / len(bests_acc)
        std_acc = math.sqrt(sum((x - mean_acc) ** 2 for x in bests_acc) / len(bests_acc))
        lines.append("| " + " | ".join([
            scene, str(len(bests_dps)),
            "/".join(fmt(value) for value in bests_dps),
            fmt(mean_dps) + "±" + fmt(std_dps),
            "/".join(fmt(value) for value in bests_acc),
            fmt(mean_acc) + "±" + fmt(std_acc)]) + " |")
    lines.append("")

    lines.append("## 4. 相位/诊断与开火门控（每 session 取该场景最好 attempt 的诊断摘要）")
    lines.append("")
    lines.append("| session | 场景 | diagnostic top3 | TEMP_LOST% | can_control% | can_fire% | "
                 "denied | settled 子原因 top2 |")
    lines.append("|---|---|---|---|---|---|---|---|")
    for session in sessions:
        for entry in sorted(session["attempts"],
                            key=lambda e: (SCENE_ORDER.index(e["scene"])
                                           if e["scene"] in SCENE_ORDER else 9, e["attempt"])):
            coverage = entry.get("coverage") or {}
            io = entry.get("io") or {}
            diagnostics = list((coverage.get("diagnostic_counts") or {}).items())[:3]
            diagnostic_text = ", ".join(str(name) + ":" + str(int(value))
                                        for name, value in diagnostics)
            denied = ", ".join(str(name) + ":" + str(int(value)) for name, value in
                               list((io.get("denied") or {}).items())[:4])
            sub = ", ".join(str(name) + ":" + str(int(value)) for name, value in
                            list((io.get("settled_sub_reasons") or {}).items())[:2])
            lines.append("| " + " | ".join(str(x) for x in [
                session["name"], entry["scene"],
                diagnostic_text or "-",
                fmt((coverage.get("phase_percent") or {}).get("TEMP_LOST"), 1),
                fmt(io.get("can_control_percent"), 1),
                fmt(io.get("can_fire_percent"), 1), denied or "-", sub or "-"]) + " |")
    lines.append("")

    lines.append("## 5. 弹道分类与可转化命中上界")
    lines.append("")
    lines.append("| session | 场景 | # | Armor | Body | Env | QF | Expired | 弹着偏移 cm | "
                 "近失<4/擦边4-8/远失>8 | QF可转化 | 归零上界命中 |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for session in sessions:
        for entry in sorted(session["attempts"],
                            key=lambda e: (SCENE_ORDER.index(e["scene"])
                                           if e["scene"] in SCENE_ORDER else 9, e["attempt"])):
            ball = entry.get("ballistics") or {}
            kinds = ball.get("kinds") or {}
            classes = ball.get("miss_classes_bias_corrected") or {}
            lines.append("| " + " | ".join(str(x) for x in [
                session["name"], entry["scene"], entry["attempt"],
                kinds.get("Armor", 0), kinds.get("Body", 0), kinds.get("Environment", 0),
                kinds.get("QueryFailure", 0), kinds.get("Expired", 0),
                fmt(ball.get("impact_offset_norm_cm"), 1),
                str(classes.get("near_lt4cm", 0)) + "/" + str(classes.get("edge_4_8cm", 0))
                + "/" + str(classes.get("far_gt8cm", 0)),
                ball.get("convertible_qf", 0), ball.get("upper_bound_hits", 0)]) + " |")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("生成：python3 experiments/analyze_run.py <run> 逐 run；"
                 "python3 experiments/baseline_table.py <baseline 目录> 汇总。")
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description="Merge analyze_run.py summaries into a matrix")
    parser.add_argument("baseline", type=Path)
    args = parser.parse_args()
    baseline = args.baseline.resolve()
    sessions = load_sessions(baseline)
    if not sessions:
        raise SystemExit("no runs/*/summary.json found under " + str(baseline))
    (baseline / "matrix.md").write_text(render(baseline, sessions), encoding="utf-8")
    (baseline / "matrix.json").write_text(json.dumps({
        "baseline": str(baseline),
        "sessions": [{key: value for key, value in session.items() if key != "attempts"}
                     for session in sessions],
        "attempts": [{"session": session["name"], **entry}
                     for session in sessions for entry in session["attempts"]],
    }, indent=2, ensure_ascii=False))
    print(json.dumps({"matrix": str(baseline / "matrix.md"),
                      "sessions": [session["name"] for session in sessions]},
                     ensure_ascii=False))


if __name__ == "__main__":
    main()
