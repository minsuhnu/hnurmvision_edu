#!/usr/bin/env bash
# Round 14b matrix after the lightbar aspect gate: far + motion (opencv) + hybrid motion.
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
OUT=${1:-/home/minsu/RM/r14b}
mkdir -p "$OUT"
COMMON=(--seconds 20 --attempts 2 --attempt-retries 0 --lock
  --binary build/training --tracking configs/lesson05_tracking.yaml
  --sim-yaml configs/simulation.yaml
  --sim simulation/simulator/target/release/daedalus)
rm -rf "$OUT/opencv_far" "$OUT/opencv_motion" "$OUT/hybrid_motion"
bash experiments/run.sh --out "$OUT/opencv_far" --detector opencv "${COMMON[@]}" \
  --scenes static --sim-set training.targets_x=-5.0
bash experiments/run.sh --out "$OUT/opencv_motion" --detector opencv "${COMMON[@]}" \
  --scenes translation,rotation --sim-set training.targets_x=-6.5 \
  --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265 \
  --sim-set training.rotation_speed=2.0
bash experiments/run.sh --out "$OUT/hybrid_motion" --detector hybrid "${COMMON[@]}" \
  --scenes translation,rotation --sim-set training.targets_x=-6.5 \
  --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265 \
  --sim-set training.rotation_speed=2.0
echo R14B_DONE
