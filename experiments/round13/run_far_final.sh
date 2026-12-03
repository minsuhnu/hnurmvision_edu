#!/usr/bin/env bash
# Far static re-check after removing the unconditional large-armor rejection.
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
rm -rf /home/minsu/RM/r13_far_final
bash experiments/run.sh --out /home/minsu/RM/r13_far_final --detector opencv \
  --scenes static --seconds 20 --attempts 2 --attempt-retries 0 --lock \
  --binary build/training --tracking configs/lesson05_tracking.yaml \
  --sim-yaml configs/simulation.yaml --sim-set training.targets_x=-5.0 \
  --sim simulation/simulator/target/release/daedalus
echo FAR_DONE
