#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/environment_render_$id" SOURCE="$WORK_DIR/reports/alignment/environment_uv_20261204_154441_27128/environment_uv_candidate.xml"
IMAGES="$DATA_DIR/raw/paired/environment_render_$id"; mkdir -p "$OUT" "$IMAGES"
b=0; MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/prepare.py" >"$OUT/prepare.log" 2>&1 || b=$?
echo "prepare $b" | tee "$OUT/status.txt"
if [[ "$b" == 0 ]]; then
 for task in red yellow blue; do
 case "$task" in
 red) rel=kinematic_v3_20261204_131030_15762;;
 yellow) rel=rgb_validation_20261204_135034_18478/yellow/reference;;
 blue) rel=rgb_next_20261204_140319_20480/blue_lift/reference;;
 esac
 export RESPONSE_DIR="$OUT/$task" PAIR_IMAGES="$IMAGES/$task" CANDIDATE="$SOURCE"
 mkdir -p "$RESPONSE_DIR" "$PAIR_IMAGES"
 if [[ ! -s "$WORK_DIR/reports/alignment/$rel/snapshots.json" || ! -d "$DATA_DIR/raw/paired/$rel/isaac" ]]; then echo "$task missing input" | tee -a "$OUT/status.txt"; continue; fi
 cp "$WORK_DIR/reports/alignment/$rel/snapshots.json" "$RESPONSE_DIR/"; ln -s "$DATA_DIR/raw/paired/$rel/isaac" "$PAIR_IMAGES/isaac"
 c=0; MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/replay.py" >"$RESPONSE_DIR/run.log" 2>&1 || c=$?
 echo "$task $c" | tee -a "$OUT/status.txt"
 done
fi
tar -czf "$OUT.tar.gz" -C "$OUT" . -C "$IMAGES" .; echo "UPLOAD: $OUT.tar.gz"
