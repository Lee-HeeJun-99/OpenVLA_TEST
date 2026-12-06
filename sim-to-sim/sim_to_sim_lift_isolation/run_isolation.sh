#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml"
SOURCE="$WORK_DIR/reports/alignment/base_audit_20261204_124845_14153/isaac_grasp.json"
test -s "$SOURCE"; test -f "$CANDIDATE"; test -w "$DATA_DIR"
id="$(date +%Y%m%d_%H%M%S)_$$"
export RESPONSE_DIR="$WORK_DIR/reports/alignment/lift_isolation_$id"
mkdir -p "$RESPONSE_DIR"
cp "$SOURCE" "$RESPONSE_DIR/isaac_grasp.json"
sha256sum "$SOURCE" "$CANDIDATE" > "$RESPONSE_DIR/input_sha256.txt"
set +e
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/compare.py" > "$RESPONSE_DIR/run.log" 2>&1
rc=$?
if [[ "$rc" == 0 && ! -s "$RESPONSE_DIR/comparison.json" ]]; then rc=98; fi
printf 'MuJoCo exit: %s\n' "$rc" | tee "$RESPONSE_DIR/status.txt"
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" . || exit 1
echo "UPLOAD: $RESPONSE_DIR.tar.gz"
exit "$rc"
