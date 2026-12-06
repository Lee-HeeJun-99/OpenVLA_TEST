#!/usr/bin/env bash
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml"
export CHECK_DIR="$WORK_DIR/reports/alignment/check_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$CHECK_DIR"
set +e
MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/check.py" 2>&1 | tee "$CHECK_DIR/run.log"
a=${PIPESTATUS[0]}
set -e
printf 'Check exit: %s\n' "$a" > "$CHECK_DIR/status.txt"
tar -czf "$CHECK_DIR.tar.gz" -C "$CHECK_DIR" .
echo "UPLOAD: $CHECK_DIR.tar.gz"
exit "$a"
