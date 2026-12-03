#!/usr/bin/env bash
# Round 15 matrix: KF target filter (anisotropic measurement noise).
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
OUT=${1:-/home/minsu/RM/r15_final}
mkdir -p "$OUT"
COMMON=(--seconds 20 --attempts 2 --attempt-retries 0 --lock
  --binary build/training --tracking configs/lesson05_tracking.yaml
  --sim-yaml configs/simulation.yaml
  --sim simulation/simulator/target/release/daedalus)
for phase in near far motion; do
  case "$phase" in
    near) scene=(--scenes static --sim-set training.targets_x=-8.0) ;;
    far) scene=(--scenes static --sim-set training.targets_x=-5.0) ;;
    motion) scene=(--scenes translation,rotation --sim-set training.targets_x=-6.5
      --sim-set training.translation_amplitude=0.5 --sim-set training.translation_period=3.14159265
      --sim-set training.rotation_speed=2.0) ;;
  esac
  rm -rf "$OUT/opencv_$phase"
  echo "=== opencv $phase ==="
  bash experiments/run.sh --out "$OUT/opencv_$phase" --detector opencv "${COMMON[@]}" "${scene[@]}"
done
rm -rf "$OUT/hybrid_motion"
echo "=== hybrid motion ==="
bash experiments/run.sh --out "$OUT/hybrid_motion" --detector hybrid "${COMMON[@]}" --scenes translation,rotation \
  --sim-set training.targets_x=-6.5 --sim-set training.translation_amplitude=0.5 \
  --sim-set training.translation_period=3.14159265 --sim-set training.rotation_speed=2.0
echo R15_DONE
