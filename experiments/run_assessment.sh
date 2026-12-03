#!/usr/bin/env bash
# Rehearse the four course events in the local Daedalus teaching scene.
set -euo pipefail
if [[ $# -ne 1 ]]; then
    echo "Usage: bash $0 NEW_OUTPUT_DIRECTORY" >&2
    exit 2
fi
out=$(realpath -m -- "$1")
mkdir -- "$out"
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo"

binary=${RM_TRAINING_BINARY:-$repo/build/training}
tracking=${RM_TRACKING_CONFIG:-$repo/configs/lesson05_tracking.yaml}
common=(--seconds 20 --attempts 2 --attempt-retries 0 --lock
    --binary "$binary" --tracking "$tracking" --sim-yaml "$repo/configs/simulation.yaml")
if [[ -n ${RM_POSE_WEIGHTS:-} ]]; then
    common+=(--weights "$RM_POSE_WEIGHTS")
fi
if [[ -n ${RM_POSE_PYTHON:-} ]]; then
    common+=(--pose-python "$RM_POSE_PYTHON")
fi

incomplete=0
for mode in hybrid opencv; do
    for phase in near far motion; do
        case "$phase" in
            near) scene=(--scenes static --sim-set training.targets_x=-8.0) ;;
            far) scene=(--scenes static --sim-set training.targets_x=-5.0) ;;
            motion) scene=(--scenes translation,rotation --sim-set training.targets_x=-6.5
                --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265
                --sim-set training.rotation_speed=2.0) ;;
        esac
        run="$out/${mode}_${phase}"
        if ! bash experiments/run.sh --out "$run" --detector "$mode" "${common[@]}" "${scene[@]}"; then
            incomplete=1
            continue
        fi
        if ! /usr/bin/python3 -c 'import json,sys; sys.exit(not json.load(open(sys.argv[1]))["ok"])' \
                "$run/run_summary.json"; then
            echo "Incomplete attempts: $run/run_summary.json" >&2
            incomplete=1
        fi
    done
done
exit "$incomplete"
