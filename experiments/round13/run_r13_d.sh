#!/usr/bin/env bash
# Translation A/B: isolate detection+latency changes from the rotation model / range smoothing.
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
for variant in no_model_no_smooth no_model; do
  rm -rf /home/minsu/RM/r13_d_$variant
  bash experiments/run.sh --out /home/minsu/RM/r13_d_$variant --detector opencv \
    --scenes translation --seconds 20 --attempts 2 --lock \
    --binary build/training --tracking /home/minsu/RM/r13_cfg/$variant.yaml \
    --sim-yaml configs/simulation.yaml \
    --sim-set training.targets_x=-6.5 --sim-set training.translation_amplitude=0.5 \
    --sim-set training.translation_period=3.14159265 \
    --sim simulation/simulator/target/release/daedalus
done
echo DONE_D
