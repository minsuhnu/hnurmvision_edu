#!/usr/bin/env bash
# A/B: detection policy fully reverted (max_bar_ratio=0) with tracking/aim improvements kept.
set -uo pipefail
cd /home/minsu/RM/hnurmvision_edu
OUT=/home/minsu/RM/r13_check3
mkdir -p "$OUT"
python3 - <<'EOF'
src=open('configs/simulation.yaml').read()
src=src.replace('  max_bar_ratio: 3.0','  max_bar_ratio: 0.0')
open('/home/minsu/RM/r13_cfg/sim_nogate.yaml','w').write(src)
EOF
COMMON=(--seconds 20 --attempts 2 --attempt-retries 0 --lock --detector opencv
  --binary build/training --tracking configs/lesson05_tracking.yaml
  --sim-yaml /home/minsu/RM/r13_cfg/sim_nogate.yaml
  --sim simulation/simulator/target/release/daedalus)
rm -rf "$OUT/far" "$OUT/rot" "$OUT/near"
bash experiments/run.sh --out "$OUT/far" "${COMMON[@]}" --scenes static --sim-set training.targets_x=-5.0
bash experiments/run.sh --out "$OUT/rot" "${COMMON[@]}" --scenes rotation --sim-set training.targets_x=-6.5 --sim-set training.rotation_speed=2.0
bash experiments/run.sh --out "$OUT/near" "${COMMON[@]}" --scenes static --sim-set training.targets_x=-8.0
echo CHECK3_DONE
