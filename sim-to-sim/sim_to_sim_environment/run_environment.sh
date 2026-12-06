#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export RESPONSE_DIR="$WORK_DIR/reports/alignment/environment_$id" CANDIDATE="$WORK_DIR/reports/alignment/source_aligned_20261204_143831_23576/source_aligned.xml"
mkdir -p "$RESPONSE_DIR"
set +e
( cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/environment_$id" --steps 1 ) >"$RESPONSE_DIR/isaac.log" 2>&1
a=$?
if [[ ! -s "$RESPONSE_DIR/isaac_render_inputs.json" || ! -s "$RESPONSE_DIR/runtime_contact.json" ]] || grep -q A0509_CONTROL_FATAL_EXCEPTION "$RESPONSE_DIR/isaac.log"; then a=98; fi
b=99
if [[ "$a" == 0 ]]; then MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/build.py" >"$RESPONSE_DIR/build.log" 2>&1; b=$?; fi
printf 'Isaac exit: %s\nBuild exit: %s\n' "$a" "$b" | tee "$RESPONSE_DIR/status.txt"
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .
echo "UPLOAD: $RESPONSE_DIR.tar.gz"
[[ "$a" == 0 && "$b" == 0 ]]
