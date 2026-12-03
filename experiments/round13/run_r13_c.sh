#!/usr/bin/env bash
# Round 13 candidate C: detection gate + immediate recovery + whole-vehicle rotation model
# + range smoothing + vertical bias + immediate command publication.
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
rm -rf /home/minsu/RM/r13_c_motion
bash experiments/run.sh --out /home/minsu/RM/r13_c_motion --detector opencv \
  --scenes translation,rotation --seconds 20 --attempts 2 --lock \
  --binary build/training --tracking configs/lesson05_tracking.yaml \
  --sim-yaml configs/simulation.yaml \
  --sim-set training.targets_x=-6.5 --sim-set training.translation_amplitude=0.5 \
  --sim-set training.translation_period=3.14159265 --sim-set training.rotation_speed=2.0 \
  --sim simulation/simulator/target/release/daedalus
echo DONE_C
