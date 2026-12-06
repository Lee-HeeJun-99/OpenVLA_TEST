#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml"
id="$(date +%Y%m%d_%H%M%S)_$$"
export RESPONSE_DIR="$WORK_DIR/reports/alignment/source_audit_$id"
mkdir -p "$RESPONSE_DIR"
set +e
(
 cd "$ISAAC_A0509_ROOT"
 source common.sh
 "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/source_audit_$id" --steps 1
) >"$RESPONSE_DIR/isaac.log" 2>&1
a=$?
if [[ "$a" == 0 ]] && { [[ ! -s "$RESPONSE_DIR/isaac_render_inputs.json" ]] || grep -q A0509_CONTROL_FATAL_EXCEPTION "$RESPONSE_DIR/isaac.log"; }; then a=98; fi
MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/audit_mj.py" >"$RESPONSE_DIR/mujoco.log" 2>&1
b=$?
if [[ "$b" == 0 && ! -s "$RESPONSE_DIR/mujoco_render_inputs.json" ]]; then b=98; fi
printf 'Isaac exit: %s\nMuJoCo exit: %s\n' "$a" "$b" | tee "$RESPONSE_DIR/status.txt"
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .
echo "UPLOAD: $RESPONSE_DIR.tar.gz"
[[ "$a" == 0 && "$b" == 0 ]]
