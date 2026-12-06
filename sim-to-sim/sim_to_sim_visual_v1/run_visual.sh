#!/usr/bin/env bash
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
cd "$HERE/.."
source configs/env.sh
id=$(date +%Y%m%d_%H%M%S)_$$
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/20261204_102950_5533/scene.xml"
export VISUAL_MODEL="$WORK_DIR/assets/mujoco/aligned/visual_$id"
export VISUAL_REPORT="$WORK_DIR/reports/alignment/visual_$id"
export VISUAL_IMAGES="$DATA_DIR/raw/mujoco/alignment/visual_$id"
mkdir -p "$VISUAL_MODEL" "$VISUAL_REPORT" "$VISUAL_IMAGES"
set +e
MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/visual.py" 2>&1 | tee "$VISUAL_REPORT/run.log"
a=${PIPESTATUS[0]}
set -e
printf 'Visual exit: %s\n' "$a" > "$VISUAL_REPORT/status.txt"
tar -czf "$VISUAL_REPORT.tar.gz" -C "$VISUAL_REPORT" . -C "$VISUAL_IMAGES" .
echo "UPLOAD: $VISUAL_REPORT.tar.gz"
exit "$a"
