#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml"
export REF="$WORK_DIR/reports/alignment/response_20261204_105643_7705/isaac_response.json"
export OUT="$WORK_DIR/reports/alignment/velocity_constraint_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$OUT"
set +e
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/velocity_constraint.py" 2>&1 | tee "$OUT/run.log"
rc=${PIPESTATUS[0]}
set -e
printf 'exit: %s\n' "$rc" > "$OUT/status.txt"
tar -czf "$OUT.tar.gz" -C "$OUT" .
echo "UPLOAD: $OUT.tar.gz"
exit "$rc"
