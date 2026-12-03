"""Final acceptance report: aggregate several analyzed runs under condition labels.

Reads (or produces) experiments/analyze_run.py summaries for every run and writes one
final_report.md / final_report.json with condition x scene tables, pass/fail checks,
and the evidence file list (per-attempt score-panel screenshots).

Usage:
  python3 experiments/final_report.py --out experiments/final_20261203 \
      3m_static=experiments/final_20261203/runs/3m_static \
      4.5m_static=runs/4p5m_static 6m_static=runs/6m_static 3m_hybrid=runs/3m_hybrid ...
"""
import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_run  # noqa: E402

SCENE_ORDER = ["static", "translation", "rotation"]


def fmt(value, digits=2):
    if value is None:
        return "-"
    if isinstance(value, float):
        return "-" if not math.isfinite(value) else format(value, "." + str(digits) + "f")
    return str(value)


def load_run(label, run_dir):
    run = Path(run_dir).resolve()
    summary_path = run / "summary.json"
    if summary_path.is_file():
        summary = json.loads(summary_path.read_text())
    else:
        import types
        namespace = types.SimpleNamespace(run=run, out=None, scene=None, attempt=None,
                                          json_only=True)
        summary, _ = analyze_run.analyze(namespace)
    return {"label": label, "dir": str(run), "summary": summary}


def condition_row(run):
    meta = run["summary"]["run"]
    provenance = meta.get("provenance") or {}
    hashes = provenance.get("inputs_sha256") or {}
    short = {Path(key).name: value[:12] for key, value in hashes.items()
             if Path(key).name in ("training", "lesson05_tracking.yaml", "simulation.yaml")}
    overrides = provenance.get("sim_overrides") or {}
    return {
        "label": run["label"],
        "dir": run["dir"],
        "distance_m": meta.get("target_distance_m"),
        "detector": meta.get("detector"),
        "seconds": meta.get("seconds_per_window"),
        "scenes": ", ".join(meta.get("scenes") or []),
        "sim_overrides": overrides,
        "hashes": short,
        "warnings": run["summary"].get("warnings") or [],
    }


def aggregate_by_condition_scene(runs):
    rows = []
    for run in runs:
        for scene in SCENE_ORDER:
            entries = [entry for entry in run["summary"]["attempts"]
                       if entry["scene"] == scene]
            ok = [entry for entry in entries if entry.get("status") == "ok"]
            if not ok:
                continue
            dps = [entry["score"]["dps"] for entry in ok]
            upper = [entry.get("upper_bound_dps") or 0.0 for entry in ok]
            accuracy = [entry["score"]["accuracy_percent"] for entry in ok]
            control = [(entry.get("coverage") or {}).get("control_percent", 0.0)
                       for entry in ok]
            can_fire = [(entry.get("io") or {}).get("can_fire_percent", 0.0) for entry in ok]
            launch_rate = [entry.get("launches_per_second") or 0.0 for entry in ok]
            incl_qf = [entry.get("hit_rate_incl_qf_percent") or 0.0 for entry in ok]
            rows.append({
                "label": run["label"], "dir": run["dir"], "scene": scene,
                "attempts": len(ok), "attempts_total": len(entries),
                "dps_best": max(dps), "dps_mean": sum(dps) / len(dps),
                "upper_dps_best": max(upper), "upper_dps_mean": sum(upper) / len(upper),
                "accuracy_best": max(accuracy),
                "accuracy_mean": sum(accuracy) / len(accuracy),
                "hit_rate_incl_qf_mean": sum(incl_qf) / len(incl_qf),
                "control_mean": sum(control) / len(control),
                "can_fire_mean": sum(can_fire) / len(can_fire),
                "launch_rate_mean": sum(launch_rate) / len(launch_rate),
                "hits_total": sum(entry["score"]["hits"] for entry in ok),
                "shots_total": sum(entry["score"]["shots"] for entry in ok),
                "off_total": sum(entry["score"].get("off_target", 0) for entry in ok),
                "reacquired_total": sum((entry.get("coverage") or {}).get("reacquired", 0)
                                        for entry in ok),
            })
    return rows


def render(report, runs):
    lines = []
    lines.append("# 最终验收证据报告")
    lines.append("")
    lines.append("全部为 Daedalus 仿真闭环、计分面板口径；GT 仅用于离线评估；QF 相关为推断并单独标注。")
    lines.append("")
    lines.append("## 1. 条件清单")
    lines.append("")
    lines.append("| 条件 | 目录 | 距离 m | 后端 | 场景 | sim 覆盖 | 构建/tracking sha256 | 告警 |")
    lines.append("|---|---|---|---|---|---|---|---|")
    for row in report["conditions"]:
        lines.append("| " + " | ".join(str(x) for x in [
            row["label"], row["dir"], fmt(row["distance_m"], 1), row["detector"],
            row["scenes"], json.dumps(row["sim_overrides"], ensure_ascii=False),
            json.dumps(row["hashes"], ensure_ascii=False),
            "; ".join(row["warnings"]) or "-"]) + " |")
    lines.append("")

    lines.append("## 2. 汇总（条件 × 场景）")
    lines.append("")
    lines.append("| 条件 | 场景 | attempts(ok) | DPS best/mean | 上界DPS best/mean | "
                 "acc% best/mean | 含QF命中率 mean | control% mean | can_fire% mean | "
                 "launch/s mean | reacq | hits/shots | off |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for row in report["aggregate"]:
        lines.append("| " + " | ".join(str(x) for x in [
            row["label"], row["scene"],
            str(row["attempts"]) + "/" + str(row["attempts_total"]),
            fmt(row["dps_best"]) + " / " + fmt(row["dps_mean"]),
            fmt(row["upper_dps_best"]) + " / " + fmt(row["upper_dps_mean"]),
            fmt(row["accuracy_best"]) + " / " + fmt(row["accuracy_mean"]),
            fmt(row["hit_rate_incl_qf_mean"], 1),
            fmt(row["control_mean"], 1), fmt(row["can_fire_mean"], 1),
            fmt(row["launch_rate_mean"], 1), row["reacquired_total"],
            str(row["hits_total"]) + "/" + str(row["shots_total"]), row["off_total"]]) + " |")
    lines.append("")

    lines.append("## 3. 每 attempt 明细")
    lines.append("")
    lines.append("| 条件 | 场景 | # | 状态 | shots | hits | acc% | DPS | 上界DPS | off | test_s | "
                 "launch/s | control% | TRACK% | can_fire% | proc p50/p95 | age p50/p95 | "
                 "面板截图 |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for run in runs:
        for entry in sorted(run["summary"]["attempts"],
                            key=lambda e: (SCENE_ORDER.index(e["scene"])
                                           if e["scene"] in SCENE_ORDER else 9,
                                           e["attempt"])):
            score = entry.get("score") or {}
            coverage = entry.get("coverage") or {}
            io = entry.get("io") or {}
            processing = coverage.get("processing_ms") or {}
            age = coverage.get("age_ms") or {}
            phases = coverage.get("phase_percent") or {}
            panel = entry.get("panel_png")
            lines.append("| " + " | ".join(str(x) for x in [
                run["label"], entry["scene"], entry["attempt"], entry.get("status"),
                score.get("shots", "-"), score.get("hits", "-"),
                fmt(score.get("accuracy_percent")), fmt(score.get("dps")),
                fmt(entry.get("upper_bound_dps"), 1), score.get("off_target", "-"),
                fmt(score.get("test_seconds"), 1),
                fmt(entry.get("launches_per_second"), 1),
                fmt(coverage.get("control_percent"), 1),
                fmt(phases.get("TRACKING"), 1), fmt(io.get("can_fire_percent"), 1),
                fmt(processing.get("p50"), 1) + "/" + fmt(processing.get("p90"), 1),
                fmt(age.get("p50"), 1) + "/" + fmt(age.get("p90"), 1),
                Path(panel).name if panel else "-"]) + " |")
    lines.append("")

    lines.append("## 4. 弹道分类")
    lines.append("")
    lines.append("| 条件 | 场景 | # | Armor | Body | Env | QF | Expired | QF可转化 | "
                 "近失<4/擦边4-8/远失>8 |")
    lines.append("|---|---|---|---|---|---|---|---|---|---|")
    for run in runs:
        for entry in sorted(run["summary"]["attempts"],
                            key=lambda e: (SCENE_ORDER.index(e["scene"])
                                           if e["scene"] in SCENE_ORDER else 9,
                                           e["attempt"])):
            ball = entry.get("ballistics") or {}
            kinds = ball.get("kinds") or {}
            classes = ball.get("miss_classes_bias_corrected") or {}
            lines.append("| " + " | ".join(str(x) for x in [
                run["label"], entry["scene"], entry["attempt"],
                kinds.get("Armor", 0), kinds.get("Body", 0), kinds.get("Environment", 0),
                kinds.get("QueryFailure", 0), kinds.get("Expired", 0),
                ball.get("convertible_qf", 0),
                str(classes.get("near_lt4cm", 0)) + "/" + str(classes.get("edge_4_8cm", 0))
                + "/" + str(classes.get("far_gt8cm", 0))]) + " |")
    lines.append("")

    lines.append("## 5. 验收检查")
    lines.append("")
    lines.append("| 条件 | 检查 | 结果 |")
    lines.append("|---|---|---|")
    for check in report["checks"]:
        lines.append("| " + " | ".join([check["label"], check["name"], check["result"]]) + " |")
    lines.append("")

    lines.append("## 6. 证据文件")
    lines.append("")
    for run in runs:
        lines.append("- " + run["label"] + "：" + run["dir"])
        for entry in run["summary"]["attempts"]:
            if entry.get("panel_png"):
                lines.append("  - 面板截图：" + entry["panel_png"])
            if entry.get("scores_json"):
                lines.append("  - 计分导出：" + entry["scores_json"])
    lines.append("")
    lines.append("## 7. 口径与备注（必读）")
    lines.append("")
    lines.append("- 全部数据为 Daedalus 仿真闭环、计分面板口径；ground truth 仅用于离线评估，"
                 "不参与在线控制。")
    lines.append("- 计分：DPS = 有效命中伤害 / 统计时长；每次 attempt 另有计分面板截图"
                 "（见第 6 节证据文件清单）。单轮 DPS 方差较大（尤其旋转靶），结论用多 attempt"
                 "的 best/mean、跨 session 的 mean±std，以及「可转化上界 DPS」。")
    lines.append("- 后端：默认 opencv；hybrid 需要额外的 CUDA pose worker（独立进程 + 权重文件），"
                 "两种后端各自独立可运行，本报告中 hybrid 结果依赖 GPU/权重（见 provenance）。")
    lines.append("- 可转化上界 DPS = (Armor 命中 + QueryFailure 可转化 + Body 可转化) × 单发伤害 / "
                 "统计时长；QF 是仿真 swept 命中判定在旋转板上的数值失败（其轨迹终点到 GT 装甲板"
                 "中心距离与真实命中相当），计入上界属推断，报告同时给出实际 DPS。")
    lines.append("- GT 口径：gt /tf 已是 map 系；GT armor CENTER 与真实板面中心存在约 6cm 系统"
                 "几何差，绝对位置/距离仅作参考，相对运动与时序可信。")
    lines.append("- 失败/异常结果保留：见 experiments/notes/README.md 的失败实验一节与"
                 " final_checks.md 的失败项（如 scoreboard 计时异常的 attempt 已被判无效并重试）。")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("生成：python3 experiments/final_report.py --out <dir> label=run_dir ...；"
                 "单 run 指标由 experiments/analyze_run.py 产出，验收检查由 "
                 "experiments/final_checks.py 产出。")
    return "\n".join(lines) + "\n"


def build_checks(runs):
    checks = []
    for run in runs:
        label = run["label"]
        waves = run["summary"].get("warnings") or []
        checks.append({"label": label, "name": "analyze warnings",
                       "result": "; ".join(waves) or "无"})
        for entry in run["summary"]["attempts"]:
            scene = entry["scene"]
            attempt = entry["attempt"]
            score = entry.get("score") or {}
            off = score.get("off_target", 0)
            seconds = score.get("test_seconds")
            status = entry.get("status")
            checks.append({"label": label,
                           "name": scene + "_" + str(attempt) + " off_target==0",
                           "result": "通过" if off == 0 else "失败 (" + str(off) + ")"})
            checks.append({"label": label,
                           "name": scene + "_" + str(attempt) + " test_seconds≈设定值",
                           "result": "通过" if seconds and 15 <= seconds <= 25
                           else "检查 (" + fmt(seconds, 1) + ")"})
            checks.append({"label": label,
                           "name": scene + "_" + str(attempt) + " status",
                           "result": status or "-"})
    return checks


def main():
    parser = argparse.ArgumentParser(description="Build the final acceptance report")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--json-only", action="store_true")
    parser.add_argument("specs", nargs="+", help="label=run_dir pairs")
    args = parser.parse_args()
    runs = []
    for spec in args.specs:
        label, _, directory = spec.partition("=")
        if not directory:
            raise SystemExit("expected label=run_dir, got: " + spec)
        runs.append(load_run(label, directory))
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    report = {
        "conditions": [condition_row(run) for run in runs],
        "aggregate": aggregate_by_condition_scene(runs),
        "checks": build_checks(runs),
        "runs": [{"label": run["label"], "dir": run["dir"],
                  "attempts": run["summary"]["attempts"]} for run in runs],
    }
    (out / "final_report.json").write_text(json.dumps(report, indent=2,
                                                      ensure_ascii=False))
    if not args.json_only:
        (out / "final_report.md").write_text(render(report, runs), encoding="utf-8")
    print(json.dumps({"report": str(out / "final_report.md" if not args.json_only
                                    else out / "final_report.json"),
                      "conditions": [run["label"] for run in runs]},
                     ensure_ascii=False))


if __name__ == "__main__":
    main()
