#!/usr/bin/env bash
# Regression: bloom=0.5 previously caused a deterministic SIGSEGV in update_lightbar_track
# (null `selected` deref at src/lesson04_runtime.cpp). This test must complete with all
# attempts valid and no training SIGSEGV. Usage: bash experiments/regression_crash_bloom.sh [OUT]
set -uo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
OUT=${1:-/tmp/rm_crash_regression_bloom}
rm -rf "$OUT"
cd "$ROOT"
bash experiments/run.sh --out "$OUT" --detector opencv \
  --tracking configs/lesson05_tracking.yaml \
  --seconds 10 --attempts 1 --attempt-retries 0 --lock \
  --binary build/training --sim-yaml configs/simulation.yaml \
  --sim simulation/simulator/target/release/daedalus \
  --scenes static,rotation --sim-set training.targets_x=-6.5 \
  --sim-set training.rotation_speed=2.0 --sim-set vision.bloom_intensity=0.5 > "$OUT.log" 2>&1
rc=$?
python3 - "$OUT" "$rc" <<'PY'
import json, sys
from pathlib import Path
out = Path(sys.argv[1]); rc = int(sys.argv[2])
summary = json.loads((out / "run_summary.json").read_text())
bad = []
for role, meta in ((summary.get("process_returns") or {}).items()):
    if role.startswith("training") and meta != 0:
        bad.append((role, meta))
ok = summary.get("ok") and not bad
print(json.dumps({"ok": bool(ok), "runner_rc": rc, "training_returns": bad,
                  "attempts": summary.get("attempts_ok"), "restarts": summary.get("training_restarts")}, ensure_ascii=False))
sys.exit(0 if ok else 1)
PY