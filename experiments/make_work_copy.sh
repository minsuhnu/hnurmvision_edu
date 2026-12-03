#!/usr/bin/env bash
# Create an isolated working copy of the training source for one optimization track.
# The simulator binary, ROS interfaces, assets and submission tools stay shared
# (read-only), so copies are cheap and closed-loop runs always use the same simulator.
set -eo pipefail
if [[ $# -ne 1 ]]; then
  echo "usage: bash experiments/make_work_copy.sh /home/minsu/RM/work-nn" >&2
  exit 2
fi
MAIN=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
DEST=$1
if [[ -e "$DEST" ]]; then
  echo "refusing to overwrite existing path: $DEST" >&2
  exit 2
fi
mkdir -p "$DEST"
rsync -a --exclude 'build*/' --exclude '.git/' --exclude 'submission/' \
  --exclude 'simulation/simulator/target/' --exclude 'simulation/simulator/bin/' \
  --exclude 'simulation/install_interfaces/' --exclude 'simulation/build_interfaces/' \
  --exclude 'simulation/simulator/assets/' --exclude '__pycache__/' \
  "$MAIN"/ "$DEST"/
ln -sfn "$MAIN/simulation/simulator/target" "$DEST/simulation/simulator/target"
ln -sfn "$MAIN/simulation/simulator/bin" "$DEST/simulation/simulator/bin"
ln -sfn "$MAIN/simulation/install_interfaces" "$DEST/simulation/install_interfaces"
ln -sfn "$MAIN/simulation/simulator/assets" "$DEST/simulation/simulator/assets"
ln -sfn "$MAIN/submission" "$DEST/submission"
echo "created $DEST"
echo "build with: source /opt/ros/humble/setup.bash && source $DEST/simulation/install_interfaces/setup.bash && \\"
echo "  cmake -S $DEST -B $DEST/build-exp -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 && cmake --build $DEST/build-exp -j4"
