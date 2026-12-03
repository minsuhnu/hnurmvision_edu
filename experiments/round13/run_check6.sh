#!/usr/bin/env bash
# Final confirmation after the depth-robust innovation: near, far, rotation (2 attempts each).
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
OUT=/home/minsu/RM/r13_check6
mkdir -p "$OUT"
COMMON=(--seconds 20 --attempts 2 --attempt-retries 0 --lock --detector opencv
  --binary build/training --tracking configs/lesson05_tracking.yaml
  --sim-yaml configs/simulation.yaml
  --sim simulation/simulator/target/release/daedalus)
rm -rf "$OUT/near" "$OUT/far" "$OUT/rot"
bash experiments/run.sh --out "$OUT/near" "${COMMON[@]}" --scenes static --sim-set training.targets_x=-8.0
bash experiments/run.sh --out "$OUT/far" "${COMMON[@]}" --scenes static --sim-set training.targets_x=-5.0
bash experiments/run.sh --out "$OUT/rot" "${COMMON[@]}" --scenes rotation --sim-set training.targets_x=-6.5 --sim-set training.rotation_speed=2.0
echo CHECK6_DONE
