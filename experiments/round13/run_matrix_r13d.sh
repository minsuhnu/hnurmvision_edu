#!/usr/bin/env bash
# Round 13 matrix after pitch EMA: opencv near/far/motion (2 attempts x 20 s).
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
OUT=${1:-/home/minsu/RM/r13_final_d}
mkdir -p "$OUT"
COMMON=(--seconds 20 --attempts 2 --attempt-retries 0 --lock
  --binary build/training --tracking configs/lesson05_tracking.yaml
  --sim-yaml configs/simulation.yaml
  --sim simulation/simulator/target/release/daedalus)
run_one() {
  local mode=$1 phase=$2 scene
  case "$phase" in
    near) scene=(--scenes static --sim-set training.targets_x=-8.0) ;;
    far) scene=(--scenes static --sim-set training.targets_x=-5.0) ;;
    motion) scene=(--scenes translation,rotation --sim-set training.targets_x=-6.5
      --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265
      --sim-set training.rotation_speed=2.0) ;;
  esac
  local run="$OUT/${mode}_${phase}"
  rm -rf "$run"
  echo "=== $mode $phase ==="
  bash experiments/run.sh --out "$run" --detector "$mode" "${COMMON[@]}" "${scene[@]}"
}
for phase in near far motion; do run_one opencv "$phase"; done
rm -rf "$OUT/hybrid_motion"
bash experiments/run.sh --out "$OUT/hybrid_motion" --detector hybrid "${COMMON[@]}" \
  --scenes translation,rotation --sim-set training.targets_x=-6.5 \
  --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265 \
  --sim-set training.rotation_speed=2.0
echo MATRIX_DONE
