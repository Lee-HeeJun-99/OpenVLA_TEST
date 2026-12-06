#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
OUT="$WORK_DIR/reports/alignment/common_dynamic_$id"
IMG="$DATA_DIR/raw/paired/common_dynamic_$id"
mkdir -p "$OUT" "$IMG"
export CANDIDATE="$HERE/cube_a.xml"
NEXT="$WORK_DIR/reports/alignment/rgb_next_20261204_140319_20480"
RED="$WORK_DIR/reports/alignment/base_audit_20261204_124845_14153/isaac_grasp.json"
BLUE="$NEXT/blue_lift/reference/isaac_grasp.json"
for task in red blue; do
 if [[ "$task" == red ]]; then export REFERENCE="$RED" TARGET=Cube_7cm; else export REFERENCE="$BLUE" TARGET=BlueCube; fi
 for mode in linear hold; do
  export MODE="$mode" RESPONSE_DIR="$IMG/$task/$mode"
  mkdir -p "$RESPONSE_DIR" "$OUT/$task/$mode"
  b=0; MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/dynamic.py" >"$OUT/$task/$mode/run.log" 2>&1 || b=$?
  for f in comparison.json trajectory.json; do [[ ! -f "$RESPONSE_DIR/$f" ]] || cp "$RESPONSE_DIR/$f" "$OUT/$task/$mode/"; done
  echo "$task $mode $b" | tee -a "$OUT/status.txt"
 done
done
# Newly completed Blue Lift native rendering validation
export RESPONSE_DIR="$OUT/blue_native" PAIR_IMAGES="$IMG/blue_native" COMMON_CONTROL=0
mkdir -p "$RESPONSE_DIR" "$PAIR_IMAGES"
b=0
( cp "$NEXT/blue_lift/reference/snapshots.json" "$RESPONSE_DIR/"; ln -s "$DATA_DIR/raw/paired/rgb_next_20261204_140319_20480/blue_lift/reference/isaac" "$PAIR_IMAGES/isaac"; MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/replay.py" ) >"$RESPONSE_DIR/run.log" 2>&1 || b=$?
echo "blue_native $b" | tee -a "$OUT/status.txt"
# Archive all numeric outputs and a subset of phase-end frames to limit upload size.
python3 "$HERE/package.py" "$OUT" "$IMG"
echo "UPLOAD: $OUT.tar.gz"
