#!/usr/bin/env bash
# Round 13 final four-item matrix, same protocol as experiments/run_assessment.sh:
# near static 3 m, far static 6 m, medium translation 4.5 m (1 m/s), medium rotation 4.5 m
# (2 rad/s); 2 attempts x 20 s, best of two; opencv and hybrid lines.
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
OUT=${1:-/home/minsu/RM/r13_final}
mkdir -p "$OUT"
COMMON=(--seconds 20 --attempts 2 --attempt-retries 0 --lock
  --binary build/training --tracking configs/lesson05_tracking.yaml
  --sim-yaml configs/simulation.yaml
  --sim simulation/simulator/target/release/daedalus)
for mode in ${MODES:-opencv hybrid}; do
  for phase in near far motion; do
    case "$phase" in
      near) scene=(--scenes static --sim-set training.targets_x=-8.0) ;;
      far) scene=(--scenes static --sim-set training.targets_x=-5.0) ;;
      motion) scene=(--scenes translation,rotation --sim-set training.targets_x=-6.5
        --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265
        --sim-set training.rotation_speed=2.0) ;;
    esac
    run="$OUT/${mode}_${phase}"
    rm -rf "$run"
    echo "=== $mode $phase ==="
    bash experiments/run.sh --out "$run" --detector "$mode" "${COMMON[@]}" "${scene[@]}"
  done
done
echo MATRIX_DONE
