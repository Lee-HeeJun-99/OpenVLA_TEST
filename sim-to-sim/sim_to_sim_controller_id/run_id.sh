#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."; source configs/env.sh
export ROOT="$WORK_DIR/reports/alignment"
export OUT="$ROOT/controller_id_$(date +%Y%m%d_%H%M%S)_$$"
export CANDIDATE="$ROOT/source_aligned_20261204_143831_23576/source_aligned.xml"
mkdir -p "$OUT"
b=0
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/identify.py" 2>&1 | tee "$OUT/run.log" || b=$?
echo "$b" > "$OUT/status.txt"
tar -czf "$OUT.tar.gz" -C "$OUT" .
echo "UPLOAD: $OUT.tar.gz"
exit "$b"
