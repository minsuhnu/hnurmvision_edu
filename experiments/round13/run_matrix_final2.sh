#!/usr/bin/env bash
# Final Round 13 matrix: hybrid motion + opencv translation re-sample.
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
OUT=${1:-/home/minsu/RM/r13_final2}
mkdir -p "$OUT"
COMMON=(--seconds 20 --attempts 2 --attempt-retries 0 --lock
  --binary build/training --tracking configs/lesson05_tracking.yaml
  --sim-yaml configs/simulation.yaml
  --sim simulation/simulator/target/release/daedalus)
rm -rf "$OUT/hybrid_motion" "$OUT/opencv_translation"
bash experiments/run.sh --out "$OUT/hybrid_motion" --detector hybrid "${COMMON[@]}" \
  --scenes translation,rotation --sim-set training.targets_x=-6.5 \
  --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265 \
  --sim-set training.rotation_speed=2.0
bash experiments/run.sh --out "$OUT/opencv_translation" --detector opencv "${COMMON[@]}" \
  --scenes translation --sim-set training.targets_x=-6.5 \
  --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265
echo FINAL2_DONE
