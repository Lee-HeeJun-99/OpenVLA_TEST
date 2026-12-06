#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
src=mask_audit_20261204_133816_17669
SOURCE_REPORT="$WORK_DIR/reports/alignment/$src"
SOURCE_IMAGES="$DATA_DIR/raw/paired/$src"
test -s "$SOURCE_REPORT/snapshots.json"; test -d "$SOURCE_IMAGES/isaac"
OUT="$WORK_DIR/reports/alignment/object_rgb_$(date +%Y%m%d_%H%M%S)_$$"
IMAGES="$DATA_DIR/raw/paired/$(basename "$OUT")"
mkdir -p "$OUT/models" "$IMAGES"
python3 "$HERE/variants.py" "$OUT/models"
for v in baseline table finger red robot combined; do
 export RESPONSE_DIR="$OUT/$v" PAIR_IMAGES="$IMAGES/$v" CANDIDATE="$OUT/models/$v.xml"
 mkdir -p "$RESPONSE_DIR" "$PAIR_IMAGES"
 cp "$SOURCE_REPORT/snapshots.json" "$RESPONSE_DIR/"
 ln -s "$SOURCE_IMAGES/isaac" "$PAIR_IMAGES/isaac"
 rc=0
 MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/replay.py" > "$RESPONSE_DIR/run.log" 2>&1 || rc=$?
 echo "$v $rc" | tee -a "$OUT/status.txt"
done
python3 "$HERE/summarize.py" "$OUT"
tar -czf "$OUT.tar.gz" -C "$OUT" . -C "$IMAGES" .
echo "UPLOAD: $OUT.tar.gz"
