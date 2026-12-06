#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"; export RESPONSE_DIR="$WORK_DIR/reports/alignment/static_friction_$id"
export SOURCE="$WORK_DIR/reports/alignment/robot_material_v2_20261204_174012_36857/candidate.xml"
mkdir -p "$RESPONSE_DIR"
trap 'tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .; echo "UPLOAD: $RESPONSE_DIR.tar.gz"' EXIT
sha256sum "$SOURCE" > "$RESPONSE_DIR/source_before.sha256"
a=0; (cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/static_friction_$id" --steps 1) > "$RESPONSE_DIR/isaac.log" 2>&1 || a=$?
echo "isaac $a" | tee "$RESPONSE_DIR/status.txt"
b=0; "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/mujoco_test.py" > "$RESPONSE_DIR/mujoco.log" 2>&1 || b=$?
echo "mujoco $b" | tee -a "$RESPONSE_DIR/status.txt"
sha256sum -c "$RESPONSE_DIR/source_before.sha256" > "$RESPONSE_DIR/source_after.log"
python3 "$HERE/summarize.py" | tee "$RESPONSE_DIR/summary.txt"
