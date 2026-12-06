#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml"
export SOURCE_REPORT="$WORK_DIR/reports/alignment/kinematic_v3_20261204_131030_15762"
export SOURCE_IMAGES="$DATA_DIR/raw/paired/kinematic_v3_20261204_131030_15762"
export RGB_OUT="$WORK_DIR/reports/alignment/rgb_audit_$(date +%Y%m%d_%H%M%S)_$$"
export RGB_IMAGES="$DATA_DIR/raw/paired/$(basename "$RGB_OUT")"
mkdir -p "$RGB_OUT" "$RGB_IMAGES"
set +e
MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/audit.py" >"$RGB_OUT/run.log" 2>&1
rc=$?
set -e
printf 'Exit: %s\n' "$rc" > "$RGB_OUT/status.txt"
tar -czf "$RGB_OUT.tar.gz" -C "$RGB_OUT" . -C "$RGB_IMAGES" .
echo "UPLOAD: $RGB_OUT.tar.gz"
exit "$rc"
