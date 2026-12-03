#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
POSE_PYTHON=${RM_POSE_PYTHON:-$HOME/miniforge3/envs/rm-vision/bin/python}
WEIGHTS=${RM_POSE_WEIGHTS:-}
BINARY=${RM_TRAINING_BINARY:-$REPO_ROOT/build/training}
TRACKING=${RM_TRACKING_CONFIG:-$REPO_ROOT/configs/lesson05_tracking.yaml}
# 默认 opencv：与课程文档一致，且不依赖 CUDA/权重，避免现场“默认启动即失败”。
MODE=opencv
FIRE=0
DEVICE=${RM_POSE_DEVICE:-auto}
CONFIG="$REPO_ROOT/configs/simulation.yaml"
usage() {
    echo "Usage: $0 [--mode hybrid|pose|opencv] [--binary training] [--config simulation.yaml]"
    echo "       [--tracking lesson05_tracking.yaml] [--weights best.pt] [--python python]"
    echo "       [--device auto|cuda|cpu] [--fire]"
    echo "  --device auto 优先 CUDA worker，不可用时回退 OpenCV DNN CPU 的 640 ONNX"
    echo "  --fire  在临时副本里把 allow_fire 设为 true（仓库默认 YAML 保持 false）"
}
while [[ $# -gt 0 ]]; do
    if [[ "$1" == --help || "$1" == -h ]]; then
        usage
        exit 0
    fi
    if [[ "$1" == --fire ]]; then
        FIRE=1
        shift
        continue
    fi
    if [[ $# -lt 2 || "$2" == --* ]]; then
        usage >&2
        exit 2
    fi
    case "$1" in
        --weights) WEIGHTS=$2; shift 2 ;;
        --python) POSE_PYTHON=$2; shift 2 ;;
        --mode) MODE=$2; shift 2 ;;
        --config) CONFIG=$2; shift 2 ;;
        --binary) BINARY=$2; shift 2 ;;
        --tracking) TRACKING=$2; shift 2 ;;
        --device) DEVICE=$2; shift 2 ;;
        *) usage >&2; exit 2 ;;
    esac
done
[[ "$MODE" == hybrid || "$MODE" == pose || "$MODE" == opencv ]] || { echo "Invalid detector mode" >&2; exit 2; }
[[ "$DEVICE" == auto || "$DEVICE" == cuda || "$DEVICE" == cpu ]] || { echo "Invalid device" >&2; exit 2; }
if [[ "$DEVICE" == auto ]]; then
    if command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi -L >/dev/null 2>&1; then DEVICE=cuda; else DEVICE=cpu; fi
fi
ONNX=${RM_POSE_ONNX:-$REPO_ROOT/models/armor_pose_640.onnx}
if [[ ! -f "$ONNX" ]]; then
    ONNX="$REPO_ROOT/../hnurmvision_edu-model/models/armor_pose_640.onnx"
fi
[[ -f "$BINARY" && -x "$BINARY" ]] || { echo "Training executable not found: $BINARY" >&2; exit 2; }
[[ -f "$CONFIG" && -r "$CONFIG" ]] || { echo "Simulation YAML not readable: $CONFIG" >&2; exit 2; }
[[ -f "$TRACKING" && -r "$TRACKING" ]] || { echo "Tracking YAML not readable: $TRACKING" >&2; exit 2; }
BINARY=$(realpath -- "$BINARY")
CONFIG=$(realpath -- "$CONFIG")
if [[ "$FIRE" == 1 ]]; then
    # 只在临时副本里打开模拟开火；仓库里的 configs/simulation.yaml 保持 allow_fire:false。
    FIRE_CONFIG=$(mktemp /tmp/rm-sim-fire.XXXXXX.yaml)
    sed 's/^allow_fire:.*/allow_fire: true/' "$CONFIG" > "$FIRE_CONFIG"
    if [[ "$(grep -c '^allow_fire: true' "$FIRE_CONFIG")" != 1 ]]; then
        echo "无法在配置副本中打开 allow_fire" >&2
        exit 2
    fi
    CONFIG="$FIRE_CONFIG"
    echo "Fire enabled in temporary config copy: $CONFIG"
fi
RM_TRACKING_CONFIG=$(realpath -- "$TRACKING")
export RM_TRACKING_CONFIG
RUNTIME_DIR=$(mktemp -d "${TMPDIR:-/tmp}/rm-pose.XXXXXX")
GPU_PID=
TRAINING_PID=
cleanup() {
    trap - INT TERM
    if [[ -n "$TRAINING_PID" ]] && kill -0 "$TRAINING_PID" 2>/dev/null; then
        kill -INT "$TRAINING_PID" 2>/dev/null || true
        wait "$TRAINING_PID" 2>/dev/null || true
    fi
    if [[ -n "$GPU_PID" ]] && kill -0 "$GPU_PID" 2>/dev/null; then
        kill -TERM "$GPU_PID" 2>/dev/null || true
        wait "$GPU_PID" 2>/dev/null || true
    fi
    echo "Runtime logs: $RUNTIME_DIR"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
export RM_DETECTOR="$MODE"
if [[ "$MODE" != opencv && "$DEVICE" == cpu ]]; then
    [[ -f "$ONNX" && -r "$ONNX" ]] || { echo "CPU Pose needs ONNX: $ONNX (set RM_POSE_ONNX)" >&2; exit 2; }
    export RM_POSE_MODEL="$ONNX"
    unset RM_POSE_SOCKET
    echo "CPU Pose backend: OpenCV DNN 640 ONNX = $ONNX"
elif [[ "$MODE" != opencv ]]; then
    if [[ -z "$WEIGHTS" ]]; then
        WEIGHTS="$REPO_ROOT/models/armor_pose.pt"
        COURSE_WEIGHTS="$REPO_ROOT/../week3/week3_submission/03_improved_pose/weights/best.pt"
        if [[ ! -f "$WEIGHTS" && -f "$COURSE_WEIGHTS" ]]; then
            WEIGHTS="$COURSE_WEIGHTS"
        fi
    fi
    [[ -f "$WEIGHTS" && -r "$WEIGHTS" ]] || { echo "Weights not readable: $WEIGHTS (set --weights or RM_POSE_WEIGHTS)" >&2; exit 2; }
    [[ -x "$POSE_PYTHON" ]] || { echo "CUDA Python not executable: $POSE_PYTHON (set --python or RM_POSE_PYTHON)" >&2; exit 2; }
    export PYTHONDONTWRITEBYTECODE=1
    export YOLO_CONFIG_DIR=${YOLO_CONFIG_DIR:-$RUNTIME_DIR/ultralytics}
    "$POSE_PYTHON" -B "$REPO_ROOT/scripts/pose_gpu_server.py" --weights "$WEIGHTS" \
        --socket "$RUNTIME_DIR/pose.sock" --ready "$RUNTIME_DIR/ready.json" > "$RUNTIME_DIR/gpu.log" 2>&1 &
    GPU_PID=$!
    for _ in {1..200}; do
        [[ -f "$RUNTIME_DIR/ready.json" && -S "$RUNTIME_DIR/pose.sock" ]] && break
        if ! kill -0 "$GPU_PID" 2>/dev/null; then cat "$RUNTIME_DIR/gpu.log" >&2; exit 1; fi
        sleep 0.2
    done
    [[ -f "$RUNTIME_DIR/ready.json" && -S "$RUNTIME_DIR/pose.sock" ]] || { echo "CUDA worker startup timed out; see $RUNTIME_DIR/gpu.log" >&2; exit 1; }
    export RM_POSE_SOCKET="$RUNTIME_DIR/pose.sock"
    cat "$RUNTIME_DIR/ready.json"
    printf '\n'
else
    unset RM_POSE_SOCKET
    unset RM_POSE_MODEL
fi
# ROS setup scripts contain optional unset variables.
set +u
source /opt/ros/humble/setup.bash
source "$REPO_ROOT/simulation/install_interfaces/setup.bash"
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-89}
export FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-$REPO_ROOT/configs/fastdds_local.xml}
export MALLOC_ARENA_MAX=${MALLOC_ARENA_MAX:-2}
cd "$REPO_ROOT"
printf 'Detector: %s\nDevice: %s\nTraining: %s\nSimulation YAML: %s\nTracking YAML: %s\n' "$MODE" "$DEVICE" "$BINARY" "$CONFIG" "$RM_TRACKING_CONFIG"
"$BINARY" "$CONFIG" &
TRAINING_PID=$!
wait "$TRAINING_PID"
