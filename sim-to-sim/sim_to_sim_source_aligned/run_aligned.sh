#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/source_aligned_$id" SOURCE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml" AUDIT="$WORK_DIR/reports/alignment/source_audit_20261204_143432_23108"
IMAGES="$DATA_DIR/raw/paired/source_aligned_$id"; mkdir -p "$OUT" "$IMAGES"
b=0; MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/build.py" >"$OUT/build.log" 2>&1 || b=$?
echo "build $b" | tee "$OUT/status.txt"
if [[ "$b" == 0 ]]; then
 for task in red yellow blue; do
 case "$task" in
 red) rel=kinematic_v3_20261204_131030_15762;;
 yellow) rel=rgb_validation_20261204_135034_18478/yellow/reference;;
 blue) rel=rgb_next_20261204_140319_20480/blue_lift/reference;;
 esac
 for variant in original aligned; do
 export RESPONSE_DIR="$OUT/$task/$variant" PAIR_IMAGES="$IMAGES/$task/$variant" CANDIDATE="$SOURCE"
 [[ "$variant" == aligned ]] && export CANDIDATE="$OUT/source_aligned.xml"
 mkdir -p "$RESPONSE_DIR" "$PAIR_IMAGES"
 if [[ ! -s "$WORK_DIR/reports/alignment/$rel/snapshots.json" || ! -d "$DATA_DIR/raw/paired/$rel/isaac" ]]; then echo "$task $variant missing input" | tee -a "$OUT/status.txt"; continue; fi
 cp "$WORK_DIR/reports/alignment/$rel/snapshots.json" "$RESPONSE_DIR/"; ln -s "$DATA_DIR/raw/paired/$rel/isaac" "$PAIR_IMAGES/isaac"
 c=0; MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/replay.py" >"$RESPONSE_DIR/run.log" 2>&1 || c=$?
 echo "$task $variant $c" | tee -a "$OUT/status.txt"
 done; done
fi
tar -czf "$OUT.tar.gz" -C "$OUT" . -C "$IMAGES" .; echo "UPLOAD: $OUT.tar.gz"
