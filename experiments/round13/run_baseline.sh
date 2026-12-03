#!/usr/bin/env bash
# Round 13 baseline: same scenes with the release simulator and the shipped binary.
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
COMMON=(--detector opencv --scenes translation,rotation --seconds 20 --attempts 2 --lock
  --binary build/training --tracking configs/lesson05_tracking.yaml
  --sim-yaml configs/simulation.yaml
  --sim-set training.targets_x=-6.5 --sim-set training.translation_amplitude=0.5
  --sim-set training.translation_period=3.14159265 --sim-set training.rotation_speed=2.0)
rm -rf /home/minsu/RM/r13_base_release /home/minsu/RM/r13_base_official
echo "=== release simulator ==="
bash experiments/run.sh --out /home/minsu/RM/r13_base_release "${COMMON[@]}"   --sim simulation/simulator/target/release/daedalus
echo "=== shipped binary ==="
bash experiments/run.sh --out /home/minsu/RM/r13_base_official "${COMMON[@]}"   --sim simulation/simulator/bin/daedalus
echo DONE
