#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 3 ]]; then
    echo "Usage: bash $0 <course-dataset> <previous-split.json> <model.onnx>" >&2
    exit 2
fi

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
dataset=$(realpath -- "$1")
split=$(realpath -- "$2")
model=$(realpath -- "$3")
output=$(mktemp -d /tmp/rm-dual-vision-r4.XXXXXX)
replay_dir="$output/replay"
printf 'Replay output: %s\n' "$output"

# pkg-config supplies the include and linker arguments for system OpenCV and Eigen.
read -r -a library_flags <<<"$(pkg-config --cflags --libs opencv4 eigen3)"
g++ -std=c++17 -O2 -pthread -Wall -Wextra -Wpedantic -I"$root/include" -I"$root/io" \
    "$root/submission/tools/dual_vision_replay.cpp" "$root/src/pose_inference.cpp" \
    "${library_flags[@]}" -o "$output/replay_images"

timeout 90s python3 -B "$root/submission/tools/dual_vision_round3.py" \
    prepare "$dataset" "$split" "$replay_dir"
python3 -B - "$replay_dir" <<'PY'
import json
import sys
from pathlib import Path

directory = Path(sys.argv[1])
rows = json.loads((directory / "scaled.manifest.json").read_text(encoding="utf-8"))
(directory / "plain.inputs.txt").write_text(
    "".join(f"{row['image']}\n" for row in rows if row["scale"] == 1), encoding="utf-8"
)
PY

for mode in opencv-fused opencv-upsample opencv-recover; do
    printf 'Scaled images: %s\n' "$mode"
    timeout 90s "$output/replay_images" "$mode" "$replay_dir/scaled.inputs.txt" \
        > "$replay_dir/scaled.$mode.jsonl"
done
for sample in course plain; do
    for mode in pose pose-tiles pose-recover; do
        printf '%s images: %s\n' "$sample" "$mode"
        env -u RM_POSE_SOCKET -u RM_POSE_CONF RM_POSE_MODEL="$model" \
            timeout 90s "$output/replay_images" "$mode" "$replay_dir/$sample.inputs.txt" \
            > "$replay_dir/$sample.$mode.jsonl"
    done
done

sha256sum -- "$model" "$output/replay_images" "$root/submission/tools/dual_vision_replay.cpp" \
    "$root/submission/tools/dual_vision_round3.py" "$root/submission/tools/summarize_dual_vision_round4.py" \
    > "$output/inputs.sha256"
python3 -B "$root/submission/tools/summarize_dual_vision_round4.py" "$replay_dir" > "$output/summary.json"
printf 'Summary: %s\n' "$output/summary.json"
