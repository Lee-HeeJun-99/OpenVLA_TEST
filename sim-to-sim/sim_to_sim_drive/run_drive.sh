#!/usr/bin/env bash
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml"
export DRIVE_DIR="$WORK_DIR/reports/alignment/drive_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$DRIVE_DIR"
set +e
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/drive.py" 2>&1 | tee "$DRIVE_DIR/run.log"
a=${PIPESTATUS[0]}
set -e
printf 'Drive exit: %s\n' "$a" > "$DRIVE_DIR/status.txt"
tar -czf "$DRIVE_DIR.tar.gz" -C "$DRIVE_DIR" .
echo "UPLOAD: $DRIVE_DIR.tar.gz"
exit "$a"
