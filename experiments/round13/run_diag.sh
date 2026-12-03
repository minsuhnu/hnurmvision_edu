#!/usr/bin/env bash
# 15 s rotation-only diagnostic: raw images + pairing geometry in detections.jsonl.
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
rm -rf /home/minsu/RM/r13_diag
bash experiments/run.sh --out /home/minsu/RM/r13_diag --detector opencv   --scenes rotation --seconds 15 --attempts 1 --lock   --binary build/training --tracking configs/lesson05_tracking.yaml   --sim-yaml configs/simulation.yaml   --sim-set training.targets_x=-6.5 --sim-set training.rotation_speed=2.0   --images --image-every 2 --sim simulation/simulator/target/release/daedalus
echo DIAG_DONE
