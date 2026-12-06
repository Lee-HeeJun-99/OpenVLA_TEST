#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml"
REF="$WORK_DIR/reports/alignment/grasp_20261204_113811_11871/isaac_grasp.json"
test -s "$REF"; test -f "$CANDIDATE"
export RESPONSE_DIR="$WORK_DIR/reports/alignment/grasp_audit_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$RESPONSE_DIR"
cp "$REF" "$RESPONSE_DIR/isaac_grasp.json"
set +e
"$ISAAC_SIM_ROOT/python.sh" "$HERE/usd_contact.py" >"$RESPONSE_DIR/usd.log" 2>&1
a=$?
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/audit.py" >"$RESPONSE_DIR/mujoco.log" 2>&1
b=$?
printf 'USD exit: %s\nMuJoCo exit: %s\n' "$a" "$b" | tee "$RESPONSE_DIR/status.txt"
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .
echo "UPLOAD: $RESPONSE_DIR.tar.gz"
[[ "$a" == 0 && "$b" == 0 ]]
