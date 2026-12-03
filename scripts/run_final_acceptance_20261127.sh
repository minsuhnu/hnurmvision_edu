#!/usr/bin/env bash
# =============================================================================
# 2026-11-27 最终验收一键复测（官方四项口径 / 双策略）
#
# 用法:
#   bash scripts/run_final_acceptance_20261127.sh OUT_DIR
#   MODES="opencv" bash scripts/run_final_acceptance_20261127.sh /tmp/rm-final
#   PHASES="near far translation rotation" bash scripts/run_final_acceptance_20261127.sh ...
#   DRY_RUN=1 bash scripts/run_final_acceptance_20261127.sh /tmp/rm-final-dryrun
#
# 默认口径（与 docs/final_acceptance_report_20261126.md §2.2 / §11 一致）:
#   MODES="opencv hybrid"（两条策略）
#   PHASES="near far motion"（每个模式三个会话）:
#     near  = 静止 3.0 m (targets_x=-8.0)
#     far   = 静止 6.0 m (targets_x=-5.0)
#     motion= 平移 4.5 m + 旋转 4.5 m 同会话
#   每个 attempt 20 s，每个场景 2 attempts 取高；--attempt-retries 1；--lock；--record。
#   若现场沿用 11-26 的单项会话口径，用 PHASES="near far translation rotation"。
#
# 产物:
#   OUT/provenance.json         冻结输入的 SHA-256 + git HEAD + 每个 run 的状态（本脚本写）
#   OUT/SHA256SUMS              对 OUT 内全部文件生成（脚本末尾；可重复生成）
#   OUT/logs/<mode>_<phase>.log 每个会话的 stdout/stderr
#   OUT/<mode>_<phase>/         experiments/bench.py 的完整证据
#                               (run_summary.json/run.json/*_scores.json/面板 PNG/录屏/
#                                provenance.json/config 副本/...)
#
# 注意:
# - 只测量，不改交付代码/配置/计分物理；--lock 全局串行，避免 X11/GPU 争抢。
# - hybrid 需要 CUDA + torch/ultralytics + 仓库外权重（见 README「hybrid 线的额外依赖」）。
# - 输出目录必须是新目录（防止覆盖历史证据）。
# - 仿真器/GPU 闭环由主控在正式复测时统一执行；DRY_RUN=1 只校验输入并打印命令，不启动进程。
# =============================================================================
set -uo pipefail

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)

usage() {
    echo "用法: bash scripts/run_final_acceptance_20261127.sh OUT_DIR" >&2
    echo "  默认: MODES=\"opencv hybrid\" PHASES=\"near far motion\"（每模式 3 会话、四项、2×20 s）" >&2
    echo "  可选 env: MODES / PHASES / SECONDS_PER_ATTEMPT=20 / ATTEMPTS=2 / ATTEMPT_RETRIES=1" >&2
    echo "            RM_TRAINING_BINARY / RM_TRACKING_CONFIG / RM_SIM_YAML / RM_SIM_BINARY" >&2
    echo "            RM_POSE_WEIGHTS / RM_POSE_PYTHON（hybrid 用；不设则用 bench 默认）" >&2
    echo "  DRY_RUN=1 只做输入校验并打印将执行的命令，不启动仿真器。" >&2
}

if [[ $# -ne 1 || "$1" == "-h" || "$1" == "--help" ]]; then
    usage
    exit 2
fi

OUT=$(realpath -m -- "$1")
MODES=${MODES:-opencv hybrid}
MODES=${MODES//,/ }
PHASES=${PHASES:-near far motion}
PHASES=${PHASES//,/ }
SECONDS_PER_ATTEMPT=${SECONDS_PER_ATTEMPT:-20}
ATTEMPTS=${ATTEMPTS:-2}
ATTEMPT_RETRIES=${ATTEMPT_RETRIES:-1}
DRY_RUN=${DRY_RUN:-0}
BINARY=${RM_TRAINING_BINARY:-$ROOT/build/training}
TRACKING=${RM_TRACKING_CONFIG:-$ROOT/configs/lesson05_tracking.yaml}
SIM_YAML=${RM_SIM_YAML:-$ROOT/configs/simulation.yaml}
SIM_BIN=${RM_SIM_BINARY:-$ROOT/simulation/simulator/target/release/daedalus}
WEIGHTS=${RM_POSE_WEIGHTS:-}
POSE_PYTHON=${RM_POSE_PYTHON:-}

fail() { echo "错误: $*" >&2; exit 2; }

[[ "$SECONDS_PER_ATTEMPT" =~ ^[0-9]+([.][0-9]+)?$ ]] || fail "SECONDS_PER_ATTEMPT 非法: $SECONDS_PER_ATTEMPT"
[[ "$ATTEMPTS" =~ ^[0-9]+$ ]] || fail "ATTEMPTS 非法: $ATTEMPTS"
[[ "$ATTEMPT_RETRIES" =~ ^[0-9]+$ ]] || fail "ATTEMPT_RETRIES 非法: $ATTEMPT_RETRIES"
[[ "$ATTEMPTS" -ge 1 ]] || fail "ATTEMPTS 必须 >= 1"
[[ "$DRY_RUN" == 0 || "$DRY_RUN" == 1 ]] || fail "DRY_RUN 只能是 0 或 1"

for mode in $MODES; do
    case "$mode" in
        opencv|hybrid) ;;
        *) fail "MODES 只支持 opencv/hybrid（pose 模式无控制输出，见 docs/strategy_audit.md §1.4）: $mode" ;;
    esac
done
for phase in $PHASES; do
    case "$phase" in
        near|far|motion|translation|rotation) ;;
        *) fail "PHASES 只支持 near/far/motion/translation/rotation: $phase" ;;
    esac
done

required=( "$TRACKING" "$SIM_YAML" "$SIM_BIN" "$ROOT/experiments/bench.py" "$ROOT/experiments/run.sh" )
if [[ "$DRY_RUN" == 0 ]]; then
    required+=( "$BINARY" )
fi
for f in "${required[@]}"; do
    [[ -f "$f" ]] || fail "缺少输入文件: $f"
done
[[ -x "$SIM_BIN" ]] || fail "仿真器不可执行: $SIM_BIN"
if [[ "$DRY_RUN" == 0 ]]; then
    [[ -x "$BINARY" ]] || fail "训练二进制不可执行: $BINARY"
fi

if [[ -e "$OUT" ]]; then
    if [[ -n "$(ls -A -- "$OUT" 2>/dev/null)" ]]; then
        fail "输出目录已存在且非空（拒绝覆盖历史证据）: $OUT"
    fi
else
    mkdir -p -- "$OUT"
fi
mkdir -p -- "$OUT/logs"

export RC_ROOT="$ROOT" RC_OUT="$OUT" RC_BINARY="$BINARY" RC_TRACKING="$TRACKING"
export RC_SIM_YAML="$SIM_YAML" RC_SIM_BIN="$SIM_BIN"
export RC_SCRIPT="$ROOT/scripts/run_final_acceptance_20261127.sh"
export RC_MODES="$MODES" RC_PHASES="$PHASES" RC_SECONDS="$SECONDS_PER_ATTEMPT"
export RC_ATTEMPTS="$ATTEMPTS" RC_RETRIES="$ATTEMPT_RETRIES" RC_DRY_RUN="$DRY_RUN"
export RC_WEIGHTS="$WEIGHTS" RC_POSE_PYTHON="$POSE_PYTHON"

# ---- 1) 冻结输入：写 OUT/provenance.json（哈希/HEAD/协议） ----
/usr/bin/python3 - <<'PY'
import datetime, hashlib, json, os, subprocess
from pathlib import Path
root = Path(os.environ["RC_ROOT"])
out = Path(os.environ["RC_OUT"])
def sha(path):
    path = Path(path)
    if not path.is_file():
        return "missing"
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()
def git(*args):
    try:
        return subprocess.run(["git", "-C", str(root), *args],
                              capture_output=True, text=True).stdout.strip()
    except OSError:
        return ""
def rel(path):
    path = Path(path)
    try:
        return str(path.resolve().relative_to(root))
    except ValueError:
        return str(path.resolve())
inputs = {
    "training_binary": Path(os.environ["RC_BINARY"]),
    "tracking_config": Path(os.environ["RC_TRACKING"]),
    "simulation_yaml": Path(os.environ["RC_SIM_YAML"]),
    "simulator_binary": Path(os.environ["RC_SIM_BIN"]),
    "simulator_config_toml": root / "simulation/simulator/config.toml",
    "fastdds_profile": root / "configs/fastdds_local.xml",
    "bench_py": root / "experiments/bench.py",
    "run_sh": root / "experiments/run.sh",
    "final_acceptance_runner": Path(os.environ["RC_SCRIPT"]),
}
for name, hint in (("hybrid_weights", "RC_WEIGHTS"), ("pose_python", "RC_POSE_PYTHON")):
    value = os.environ.get(hint, "")
    if value:
        inputs[name] = Path(value)
provenance = {
    "generated_at": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
    "dry_run": os.environ["RC_DRY_RUN"] == "1",
    "git": {
        "head": git("rev-parse", "HEAD"),
        "branch": git("rev-parse", "--abbrev-ref", "HEAD"),
        "status_porcelain": git("status", "--porcelain"),
    },
    "inputs": {name: {"path": rel(path), "sha256": sha(path)}
               for name, path in inputs.items()},
    "protocol": {
        "modes": os.environ["RC_MODES"].split(),
        "phases": os.environ["RC_PHASES"].split(),
        "seconds_per_attempt": float(os.environ["RC_SECONDS"]),
        "attempts_per_scene": int(os.environ["RC_ATTEMPTS"]),
        "attempt_retries": int(os.environ["RC_RETRIES"]),
        "lock": True,
        "record": True,
        "official_weights": {"near": 20, "far": 20, "translation": 25, "rotation": 35},
    },
    "runs": {},
}
(out / "provenance.json").write_text(json.dumps(provenance, indent=2, ensure_ascii=False))
print("provenance 已写入:", out / "provenance.json")
PY

check_summary() {
    /usr/bin/python3 - "$1" <<'PY'
import json, sys
try:
    with open(sys.argv[1]) as handle:
        summary = json.load(handle)
except Exception as error:  # noqa: BLE001
    print(f"run_summary 不可读: {error}", file=sys.stderr)
    sys.exit(1)
if not summary.get("ok"):
    print(f"run_summary.ok=false attempts_ok={summary.get('attempts_ok')}/"
          f"{summary.get('attempts_total')}", file=sys.stderr)
    sys.exit(1)
restarts = summary.get("training_restarts") or []
print(f"attempts_ok={summary.get('attempts_ok')}/{summary.get('attempts_total')} "
      f"training_restarts={len(restarts)}")
PY
}

# ---- 2) 两模式 × 三会话（/四项）官方口径 ----
runs=()
incomplete=0
started_epoch=$(date +%s)
for mode in $MODES; do
    for phase in $PHASES; do
        case "$phase" in
            near) scene=( --scenes static --sim-set training.targets_x=-8.0 ) ;;
            far) scene=( --scenes static --sim-set training.targets_x=-5.0 ) ;;
            motion) scene=( --scenes translation,rotation --sim-set training.targets_x=-6.5
                            --sim-set training.translation_amplitude=0.5
                            --sim-set training.translation_period=3.14159265
                            --sim-set training.rotation_speed=2.0 ) ;;
            translation) scene=( --scenes translation --sim-set training.targets_x=-6.5
                                 --sim-set training.translation_amplitude=0.5
                                 --sim-set training.translation_period=3.14159265 ) ;;
            rotation) scene=( --scenes rotation --sim-set training.targets_x=-6.5
                              --sim-set training.rotation_speed=2.0 ) ;;
        esac
        run="$OUT/${mode}_${phase}"
        log="$OUT/logs/${mode}_${phase}.log"
        cmd=( bash experiments/run.sh --out "$run" --detector "$mode"
              --seconds "$SECONDS_PER_ATTEMPT" --attempts "$ATTEMPTS"
              --attempt-retries "$ATTEMPT_RETRIES" --lock --record
              --binary "$BINARY" --tracking "$TRACKING" --sim-yaml "$SIM_YAML"
              --sim "$SIM_BIN" "${scene[@]}" )
        if [[ -n "$WEIGHTS" ]]; then
            cmd+=( --weights "$WEIGHTS" )
        fi
        if [[ -n "$POSE_PYTHON" ]]; then
            cmd+=( --pose-python "$POSE_PYTHON" )
        fi
        runs+=( "${mode}_${phase}" )
        echo "=== $mode / $phase ==="
        if [[ "$DRY_RUN" == 1 ]]; then
            printf 'DRY_RUN:'
            printf ' %q' "${cmd[@]}"
            printf '\n'
            continue
        fi
        if ( cd "$ROOT" && "${cmd[@]}" ) > "$log" 2>&1; then
            rc=0
        else
            rc=$?
        fi
        if [[ "$rc" -ne 0 ]]; then
            echo "警告: ${mode}/${phase} 运行器返回 $rc（见 $log）" >&2
            incomplete=1
            continue
        fi
        if check_summary "$run/run_summary.json"; then
            echo "OK: ${mode}/${phase}"
        else
            echo "警告: ${mode}/${phase} attempt 不完整（见 $run/run_summary.json）" >&2
            incomplete=1
        fi
    done
done
finished_epoch=$(date +%s)
elapsed=$((finished_epoch - started_epoch))

# ---- 3) 回写 provenance 的 run 状态 ----
export RC_RUNS="${runs[*]:-}"
export RC_INCOMPLETE="$incomplete" RC_ELAPSED="$elapsed"
/usr/bin/python3 - <<'PY'
import datetime, json, os
from pathlib import Path
out = Path(os.environ["RC_OUT"])
provenance_path = out / "provenance.json"
provenance = json.loads(provenance_path.read_text())
dry_run = provenance.get("dry_run", False)
for name in (os.environ.get("RC_RUNS") or "").split():
    run_dir = out / name
    record = {
        "run_dir": name,
        "log": f"logs/{name}.log",
        "run_summary": f"{name}/run_summary.json",
    }
    summary_path = run_dir / "run_summary.json"
    if dry_run:
        record.update({"status": "dry-run"})
    elif not summary_path.is_file():
        record.update({"status": "missing_run_summary"})
    else:
        summary = json.loads(summary_path.read_text())
        process_returns = summary.get("process_returns") or {}
        record.update({
            "status": "ok" if summary.get("ok") else "incomplete",
            "ok": bool(summary.get("ok")),
            "attempts_ok": summary.get("attempts_ok"),
            "attempts_total": summary.get("attempts_total"),
            "training_restarts": len(summary.get("training_restarts") or []),
            "training_returncodes": {key: value for key, value in process_returns.items()
                                     if key.startswith("training")},
            "scores": summary.get("scores"),
        })
    provenance["runs"][name] = record
provenance["finished_at"] = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
provenance["elapsed_seconds"] = int(os.environ["RC_ELAPSED"])
provenance["incomplete"] = os.environ["RC_INCOMPLETE"] != "0"
provenance_path.write_text(json.dumps(provenance, indent=2, ensure_ascii=False))
print("provenance 已更新 run 状态:", provenance_path)
PY

# ---- 4) SHA256SUMS（覆盖 OUT 内全部文件；追加文件后需重新生成） ----
(
    cd "$OUT" || exit 1
    find . -type f ! -name SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS
)
echo "SHA256SUMS: $OUT/SHA256SUMS（$(wc -l < "$OUT/SHA256SUMS") 个文件）"

# ---- 5) 汇总 ----
echo "证据目录: $OUT"
echo "冻结信息: $OUT/provenance.json"
echo "耗时: ${elapsed}s；会话数: ${#runs[@]}"
if [[ "$incomplete" -ne 0 ]]; then
    echo "存在不完整 attempt：请检查 logs/ 与 run_summary.json；必要时用 PHASES=\"near far translation rotation\" 重跑单项会话" >&2
    exit 1
fi
if [[ "$DRY_RUN" == 1 ]]; then
    echo "DRY_RUN 完成（未启动仿真器，未产生闭环证据）"
    exit 0
fi
echo "FINAL_ACCEPTANCE_DONE"
