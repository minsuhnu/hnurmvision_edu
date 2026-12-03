#!/usr/bin/env bash
# Verify height smoothing: far static + motion (translation & rotation).
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
OUT=/home/minsu/RM/r13_check2
mkdir -p "$OUT"
COMMON=(--seconds 20 --attempts 2 --attempt-retries 0 --lock --detector opencv
  --binary build/training --tracking configs/lesson05_tracking.yaml
  --sim-yaml configs/simulation.yaml
  --sim simulation/simulator/target/release/daedalus)
rm -rf "$OUT/far" "$OUT/motion"
bash experiments/run.sh --out "$OUT/far" "${COMMON[@]}" --scenes static --sim-set training.targets_x=-5.0
bash experiments/run.sh --out "$OUT/motion" "${COMMON[@]}" --scenes translation,rotation \
  --sim-set training.targets_x=-6.5 --sim-set training.translation_amplitude=0.5 \
  --sim-set training.translation_period=3.14159265 --sim-set training.rotation_speed=2.0
echo CHECK2_DONE
