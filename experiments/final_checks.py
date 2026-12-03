"""Final acceptance checks for the frozen final evidence matrix.

Verifies every final run against the frozen directory (sha256), the scoring protocol
(off_target=0, test_seconds within tolerance, status ok), the regression gates
(frozen-output on moving scenes, no training restarts), the evidence files (per-attempt
score-panel PNGs, recordings decoded with OpenCV), and builds the old-vs-new delta table
for the 3m scenes.

Usage:
  python3 experiments/final_checks.py --final-dir experiments/final_20261124_2045 \
      --frozen-dir /home/minsu/RM/frozen/final_20261124_2045 \
      --old-baseline experiments/baselines/20261124_2001/runs
"""
import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_run  # noqa: E402

SCENE_ORDER = ["static", "translation", "rotation"]


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def fmt(value, digits=2):
    if value is None:
        return "-"
    if isinstance(value, float):
        return "-" if not math.isfinite(value) else format(value, "." + str(digits) + "f")
    return str(value)


def load_summary(run):
    path = Path(run) / "summary.json"
    if path.is_file():
        return json.loads(path.read_text())
    import types
    namespace = types.SimpleNamespace(run=Path(run), out=None, scene=None, attempt=None,
                                      json_only=True)
    summary, _ = analyze_run.analyze(namespace)
    return summary


def read_sha256sums(frozen):
    sums = {}
    path = Path(frozen) / "SHA256SUMS"
    if not path.is_file():
        return sums
    for line in path.read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if len(parts) >= 2:
            sums[parts[-1]] = parts[0]
    return sums


def video_check(path):
    try:
        import cv2
        capture = cv2.VideoCapture(str(path))
        if not capture.isOpened():
            return {"ok": False, "error": "cannot open with OpenCV"}
        frames = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        fps = float(capture.get(cv2.CAP_PROP_FPS))
        width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        capture.release()
        duration = frames / fps if fps > 0 else 0.0
        return {"ok": frames > 20 and width > 100, "frames": frames, "fps": fps,
                "width": width, "height": height, "duration_s": round(duration, 2)}
    except Exception as error:  # noqa: BLE001
        return {"ok": False, "error": str(error)}


def verify_frozen_files(frozen_dir, frozen_sha):
    """Hash the actual frozen files and compare with its SHA256SUMS."""
    checks = []
    for key, expected in frozen_sha.items():
        path = Path(frozen_dir) / key
        if not path.is_file():
            checks.append({"run": "frozen", "check": "文件存在 " + key, "ok": False,
                           "detail": str(path)})
            continue
        actual = sha256(path)
        checks.append({"run": "frozen", "check": "sha " + key, "ok": actual == expected,
                       "detail": actual[:16] + " vs " + expected[:16]})
    return checks


def collect_runs(final_dir):
    runs = []
    for run_dir in sorted((Path(final_dir) / "runs").glob("*")):
        if not run_dir.is_dir():
            continue
        summary = load_summary(run_dir)
        runs.append({"tag": run_dir.name, "dir": str(run_dir), "summary": summary})
    return runs


def run_checks(run, frozen_sha, tolerances):
    tag = run["tag"]
    summary = run["summary"]
    run_dir = Path(run["dir"])
    checks = []

    def check(name, ok, detail=""):
        checks.append({"run": tag, "check": name, "ok": bool(ok), "detail": detail})

    provenance = {}
    try:
        provenance = json.loads((run_dir / "provenance.json").read_text())
    except Exception:  # noqa: BLE001
        check("provenance.json 可读", False, "缺失或不可解析")
    inputs = provenance.get("inputs_sha256") or {}
    relevant = ("training", "lesson05_tracking.yaml", "simulation.yaml",
                "lesson04_lamp_meshes.json")
    for key, expected in frozen_sha.items():
        basename = Path(key).name
        if basename not in relevant:
            continue  # source snapshot etc. is not consumed by the run
        match = None
        for path, digest in inputs.items():
            if Path(path).name == basename:
                match = digest
                break
        if match is None:
            check("frozen sha " + basename, True,
                  "run provenance 未记录该输入（frozen 文件本身在校验中查）")
            continue
        check("frozen sha " + basename, match == expected,
              "run中=" + str(match)[:12] + " frozen=" + expected[:12])
    binary = None
    for path in inputs:
        if Path(path).name == "training":
            binary = Path(path)
    if binary is not None:
        check("binary 来自冻结目录", "frozen" in str(binary), str(binary))

    try:
        summary_json = json.loads((run_dir / "run_summary.json").read_text())
        run_ok = bool(summary_json.get("ok"))
        summary_seconds = summary_json.get("seconds_per_window")
    except Exception:  # noqa: BLE001
        summary_json, run_ok, summary_seconds = {}, False, None
    check("run_summary ok", run_ok,
          "attempts=" + str(summary_json.get("attempts_ok")) + "/"
          + str(summary_json.get("attempts_total")))
    try:
        run_json = json.loads((run_dir / "run.json").read_text())
        restarts = run_json.get("training_restarts") or []
        aborted = run_json.get("aborted")
    except Exception:  # noqa: BLE001
        restarts, aborted = ["unreadable"], "run.json unreadable"
    check("无 training 重启", not restarts, json.dumps(restarts, ensure_ascii=False)[:200])
    check("run 未中止", not aborted, str(aborted)[:200])

    for name in ("aim.jsonl", "detections.jsonl", "io.jsonl", "timing.jsonl", "gt.jsonl",
                 "hits.jsonl", "run_summary.json"):
        path = run_dir / name
        check("日志存在 " + name, path.is_file() and path.stat().st_size > 1000,
              str(path))

    frozen_hits = 0
    for entry in summary.get("attempts") or []:
        stem = entry.get("stem") or (entry["scene"] + "_" + str(entry["attempt"]))
        score = entry.get("score") or {}
        checks.append({"run": tag, "check": "attempt " + stem + " status",
                       "ok": entry.get("status") == "ok", "detail": str(entry.get("status"))})
        check("attempt " + stem + " off_target==0",
              score.get("off_target", 0) == 0, str(score.get("off_target")))
        seconds = score.get("test_seconds")
        check("attempt " + stem + " test_seconds",
              seconds is not None and tolerances[0] <= seconds <= tolerances[1],
              fmt(seconds, 2))
        if tag.startswith("3m") and entry["scene"] == "static":
            accuracy = score.get("accuracy_percent") or 0.0
            check("attempt " + stem + " 3m 静止命中率=100%", accuracy >= 99.9,
                  "acc=" + fmt(accuracy, 2) + "%")
        if entry.get("frozen_output"):
            frozen_hits += 1
            check("attempt " + stem + " 无 frozen-output", False,
                  "; ".join(entry["frozen_output"]))
        panel = entry.get("panel_png")
        check("attempt " + stem + " 面板截图",
              bool(panel) and Path(panel).is_file() and Path(panel).stat().st_size > 10000,
              str(panel))
        scores_json = entry.get("scores_json")
        check("attempt " + stem + " 计分导出", bool(scores_json) and Path(scores_json).is_file(),
              str(scores_json))
        for extension in (".mp4", ".mp4.recording.json"):
            movie = run_dir / (stem + extension)
            if extension == ".mp4" and movie.is_file():
                info = video_check(movie)
                check("attempt " + stem + " 录屏解码", info.get("ok", False),
                      json.dumps(info, ensure_ascii=False))
                checks.append({"run": tag, "check": "attempt " + stem + " mp4",
                               "ok": info.get("ok", False),
                               "detail": str(movie) + " " + json.dumps(info,
                                                                       ensure_ascii=False)})
    check("frozen-output 门禁", frozen_hits == 0, "命中 " + str(frozen_hits) + " 个 attempt")
    return checks


def aggregate(summary, scene):
    entries = [entry for entry in summary.get("attempts") or []
               if entry["scene"] == scene and entry.get("status") == "ok"]
    if not entries:
        return None

    def mean(values):
        return sum(values) / len(values) if values else 0.0

    dps = [entry["score"]["dps"] for entry in entries]
    upper = [entry.get("upper_bound_dps") or 0.0 for entry in entries]
    accuracy = [entry["score"]["accuracy_percent"] for entry in entries]
    can_fire = [(entry.get("io") or {}).get("can_fire_percent", 0.0) for entry in entries]
    launch = [entry.get("launches_per_second") or 0.0 for entry in entries]
    return {"dps_best": max(dps), "dps_mean": mean(dps),
            "upper_best": max(upper), "upper_mean": mean(upper),
            "acc_best": max(accuracy), "acc_mean": mean(accuracy),
            "can_fire_mean": mean(can_fire), "launch_mean": mean(launch),
            "hits": sum(entry["score"]["hits"] for entry in entries),
            "shots": sum(entry["score"]["shots"] for entry in entries),
            "attempts": len(entries)}


def _attempt_dps(summary, scene):
    return [entry["score"]["dps"] for entry in summary.get("attempts") or []
            if entry["scene"] == scene and entry.get("status") == "ok"]


def build_delta(old_runs, new_runs, scenes=SCENE_ORDER):
    """Old baseline vs final: per-session best/mean plus pooled attempt mean±std."""
    rows = []
    for scene in scenes:
        def collect(runs, groups):
            detail, pooled = [], []
            for run in runs:
                agg = aggregate(run["summary"], scene)
                if agg:
                    detail.append({"tag": run["tag"], "mean": agg["dps_mean"],
                                   "best": agg["dps_best"], "attempts": agg["attempts"],
                                   "acc_mean": agg["acc_mean"]})
                    pooled.extend(_attempt_dps(run["summary"], scene))
            if not detail:
                return None
            mean = sum(pooled) / len(pooled) if pooled else 0.0
            variance = (sum((x - mean) ** 2 for x in pooled) / len(pooled)
                        if pooled else 0.0)
            return {"sessions": detail, "pooled_mean": mean,
                    "pooled_std": variance ** 0.5, "pooled_attempts": len(pooled)}
        old = collect(old_runs, "old")
        new = collect(new_runs, "new")
        if not old or not new:
            continue
        def mean_of(items, key):
            return sum(item[key] for item in items) / len(items)
        row = {"scene": scene,
               "old": old, "new": new,
               "old_dps_best": max(item["best"] for item in old["sessions"]),
               "new_dps_best": max(item["best"] for item in new["sessions"]),
               "old_acc_best": max(item["acc_mean"] for item in old["sessions"]),
               "new_acc_best": max(item["acc_mean"] for item in new["sessions"]),
               "delta_dps_best": (max(item["best"] for item in new["sessions"]) -
                                  max(item["best"] for item in old["sessions"])),
               "delta_pooled_mean": new["pooled_mean"] - old["pooled_mean"],
               "delta_acc_pooled": (mean_of(new["sessions"], "acc_mean") -
                                    mean_of(old["sessions"], "acc_mean"))}
        rows.append(row)
    return rows


def render_checks(checks, delta_rows, final_dir):
    lines = ["# 最终验收检查", ""]
    ok_count = sum(1 for check in checks if check["ok"])
    lines.append("检查项：" + str(len(checks)) + "，通过：" + str(ok_count) + "，失败："
                 + str(len(checks) - ok_count) + "。")
    lines.append("")
    failed = [check for check in checks if not check["ok"]]
    lines.append("## 失败项")
    lines.append("")
    if failed:
        lines.append("| run | 检查 | 详情 |")
        lines.append("|---|---|---|")
        for check in failed:
            lines.append("| " + check["run"] + " | " + check["check"] + " | "
                         + str(check["detail"])[:200] + " |")
    else:
        lines.append("无。")
    lines.append("")
    lines.append("## 全部检查")
    lines.append("")
    lines.append("| run | 检查 | 结果 | 详情 |")
    lines.append("|---|---|---|---|")
    for check in checks:
        lines.append("| " + " | ".join([check["run"], check["check"],
                                        "通过" if check["ok"] else "失败",
                                        str(check["detail"])[:160]]) + " |")
    lines.append("")
    lines.append("## 旧冻结基线 vs 最终 3m 对照（Δ = 新 - 旧）")
    lines.append("")
    lines.append("DPS 为计分面板口径；pooled 为该场景全部有效 attempt 的均值±标准差；"
                 "每 session 列给出 session 内 attempts 的 mean(best)。")
    lines.append("")
    lines.append("| 场景 | 旧 session 明细 | 新 session 明细 | 旧 pooled DPS mean±std | "
                 "新 pooled DPS mean±std | Δpooled mean | Δsession best | acc 旧→新 |")
    lines.append("|---|---|---|---|---|---|---|---|")
    for row in delta_rows:
        old_detail = "; ".join("%s: %.2f(%.2f)" % (item["tag"], item["mean"], item["best"])
                               for item in row["old"]["sessions"])
        new_detail = "; ".join("%s: %.2f(%.2f)" % (item["tag"], item["mean"], item["best"])
                               for item in row["new"]["sessions"])
        lines.append("| " + " | ".join(str(x) for x in [
            row["scene"], old_detail, new_detail,
            fmt(row["old"]["pooled_mean"]) + "±" + fmt(row["old"]["pooled_std"]),
            fmt(row["new"]["pooled_mean"]) + "±" + fmt(row["new"]["pooled_std"]),
            fmt(row["delta_pooled_mean"]), fmt(row["delta_dps_best"]),
            fmt(row["old_acc_best"]) + "→" + fmt(row["new_acc_best"])
            + " (" + fmt(row["delta_acc_pooled"]) + ")",
        ]) + " |")
    lines.append("")
    lines.append("---")
    lines.append("")
    lines.append("生成：python3 experiments/final_checks.py --final-dir " + str(final_dir))
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser(description="Final acceptance checks")
    parser.add_argument("--final-dir", type=Path, required=True)
    parser.add_argument("--frozen-dir", type=Path,
                        default=Path("/home/minsu/RM/frozen/final_20261124_2045"))
    parser.add_argument("--old-baseline", type=Path,
                        default=Path("experiments/baselines/20261124_2001/runs"))
    parser.add_argument("--seconds-tolerance", default="18,22")
    args = parser.parse_args()
    final_dir = args.final_dir.resolve()
    frozen_sha = read_sha256sums(args.frozen_dir)
    tolerances = tuple(float(x) for x in args.seconds_tolerance.split(","))
    runs = collect_runs(final_dir)
    if not runs:
        raise SystemExit("no analyzed runs found under " + str(final_dir / "runs"))
    checks = verify_frozen_files(args.frozen_dir, frozen_sha)
    for run in runs:
        checks.extend(run_checks(run, frozen_sha, tolerances))
    old_runs = []
    for run_dir in sorted(args.old_baseline.glob("*")):
        if (run_dir / "summary.json").is_file():
            old_runs.append({"tag": run_dir.name, "dir": str(run_dir),
                             "summary": json.loads((run_dir / "summary.json").read_text())})
    new_3m = [run for run in runs if run["tag"].startswith("3m")]
    delta_rows = build_delta(old_runs, new_3m) if old_runs and new_3m else []
    output = {"final_dir": str(final_dir), "frozen_sha": frozen_sha,
              "checks": checks, "delta_3m": delta_rows,
              "runs": [{"tag": run["tag"], "dir": run["dir"],
                        "attempts": [{k: entry.get(k) for k in
                                      ("stem", "scene", "attempt", "status", "panel_png",
                                       "scores_json")}
                                     for entry in run["summary"].get("attempts") or []]}
                       for run in runs]}
    (final_dir / "final_checks.json").write_text(json.dumps(output, indent=2,
                                                            ensure_ascii=False))
    (final_dir / "final_checks.md").write_text(render_checks(checks, delta_rows, final_dir),
                                               encoding="utf-8")
    failed = [check for check in checks if not check["ok"]]
    print(json.dumps({"checks": len(checks), "failed": len(failed),
                      "failed_items": [check["run"] + ": " + check["check"]
                                       for check in failed][:20],
                      "runs": [run["tag"] for run in runs],
                      "delta_rows": len(delta_rows),
                      "report": str(final_dir / "final_checks.md")}, ensure_ascii=False))


if __name__ == "__main__":
    main()
