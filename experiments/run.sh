#!/usr/bin/env bash
# Benchmark entry point: source the ROS 2 and project interfaces environment, then run bench.py.
set -eo pipefail
ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/humble/setup.bash
source "$ROOT/simulation/install_interfaces/setup.bash"
export LD_LIBRARY_PATH="$ROOT/simulation/simulator/bin/lib:${LD_LIBRARY_PATH:-}"
unset WAYLAND_DISPLAY WAYLAND_SOCKET
cd "$ROOT"
exec /usr/bin/python3 experiments/bench.py "$@"
