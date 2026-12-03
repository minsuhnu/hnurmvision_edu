#!/usr/bin/env bash
set -eo pipefail
REPO_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
SIM_ROOT="$REPO_ROOT/simulation"
SIM_BINARY="$SIM_ROOT/simulator/bin/daedalus"
SIM_ARGS=()
if [[ "${1:-}" == --camera-observer ]]; then
    SIM_BINARY="$SIM_ROOT/simulator/target/release/daedalus"
    SIM_ARGS+=(--camera-observer)
    if [[ ! -x "$SIM_BINARY" ]]; then
        echo 'Build the Daedalus ROS2 release binary before using --camera-observer.' >&2
        exit 2
    fi
fi
source /opt/ros/humble/setup.bash
source "$SIM_ROOT/install_interfaces/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89}
export FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-$REPO_ROOT/configs/fastdds_local.xml}
export MALLOC_ARENA_MAX=${MALLOC_ARENA_MAX:-2}
export WINIT_UNIX_BACKEND=${WINIT_UNIX_BACKEND:-x11}
if [[ "$WINIT_UNIX_BACKEND" == x11 ]]; then
    # winit 0.30 selects Wayland from these variables, ignoring WINIT_UNIX_BACKEND.
    unset WAYLAND_DISPLAY WAYLAND_SOCKET
fi
export RUST_LOG="${RUST_LOG:-warn},daedalus::training=info"
export BEVY_ASSET_ROOT="$SIM_ROOT/simulator"
export LD_LIBRARY_PATH="$SIM_ROOT/simulator/bin/lib:${LD_LIBRARY_PATH:-}"
cd "$SIM_ROOT/simulator"
exec "$SIM_BINARY" "${SIM_ARGS[@]}"
