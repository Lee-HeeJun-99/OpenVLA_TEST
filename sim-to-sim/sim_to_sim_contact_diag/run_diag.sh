#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml"
export REF="$WORK_DIR/reports/alignment/response_20261204_105643_7705/isaac_response.json"
export DIAG="$WORK_DIR/reports/alignment/contact_diag_$(date +%Y%m%d_%H%M%S)_$$"
test -f "$CANDIDATE"; test -f "$REF"; mkdir -p "$DIAG"
set +e
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/diag.py" 2>&1 | tee "$DIAG/run.log"
rc=${PIPESTATUS[0]}
set -e
printf 'exit: %s\n' "$rc" > "$DIAG/status.txt"
tar -czf "$DIAG.tar.gz" -C "$DIAG" .
echo "UPLOAD: $DIAG.tar.gz"
exit "$rc"
