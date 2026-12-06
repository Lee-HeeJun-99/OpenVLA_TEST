#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
OUT="$WORK_DIR/reports/alignment/rgb_next_$id"; IMAGES="$DATA_DIR/raw/paired/rgb_next_$id"
OLD="$WORK_DIR/reports/alignment/rgb_validation_20261204_135034_18478"
OLDIMG="$DATA_DIR/raw/paired/rgb_validation_20261204_135034_18478"
mkdir -p "$OUT" "$IMAGES"
for target in yellow blue; do
 for v in combined cube_a cube_b; do
  export RESPONSE_DIR="$OUT/$target/$v" PAIR_IMAGES="$IMAGES/$target/$v" CANDIDATE="$HERE/$v.xml" COMMON_CONTROL=0
  [[ "$v" == combined ]] && export COMMON_CONTROL=1
  mkdir -p "$RESPONSE_DIR" "$PAIR_IMAGES"
  cp "$OLD/$target/reference/snapshots.json" "$RESPONSE_DIR/"
  ln -s "$OLDIMG/$target/reference/isaac" "$PAIR_IMAGES/isaac"
  b=0; MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/replay.py" >"$RESPONSE_DIR/run.log" 2>&1 || b=$?
  echo "$target $v $b" | tee -a "$OUT/status.txt"
 done
done
export VALIDATION_TARGET=blue RESPONSE_DIR="$OUT/blue_lift/reference" PAIR_IMAGES="$IMAGES/blue_lift/reference"
mkdir -p "$RESPONSE_DIR" "$PAIR_IMAGES"
a=0
( cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/isaac_grasp.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/rgb_next_${id}_blue" --steps 1 ) >"$RESPONSE_DIR/isaac.log" 2>&1 || a=$?
if [[ "$a" == 0 ]] && { [[ ! -s "$RESPONSE_DIR/lift_result.json" ]] || grep -q A0509_CONTROL_FATAL_EXCEPTION "$RESPONSE_DIR/isaac.log"; }; then a=98; fi
echo "blue_lift isaac $a" | tee -a "$OUT/status.txt"
python3 "$HERE/summarize.py" "$OUT"
tar -czf "$OUT.tar.gz" -C "$OUT" . -C "$IMAGES" .
echo "UPLOAD: $OUT.tar.gz"
