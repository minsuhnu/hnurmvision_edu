#!/usr/bin/env bash
# Round 13 candidate B: + immediate low-threshold lightbar recovery (shot-rate recovery).
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
rm -rf /home/minsu/RM/r13_b_rot
bash experiments/run.sh --out /home/minsu/RM/r13_b_rot --detector opencv \
  --scenes rotation --seconds 20 --attempts 2 --lock \
  --binary build/training --tracking configs/lesson05_tracking.yaml \
  --sim-yaml configs/simulation.yaml \
  --sim-set training.targets_x=-6.5 --sim-set training.rotation_speed=2.0 \
  --sim simulation/simulator/target/release/daedalus
echo DONE_B
