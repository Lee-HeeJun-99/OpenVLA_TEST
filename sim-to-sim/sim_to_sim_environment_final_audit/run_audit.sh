#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export RESPONSE_DIR="$WORK_DIR/reports/alignment/environment_final_audit_$id" SOURCE="$WORK_DIR/reports/alignment/environment_uv_20261204_154441_27128/environment_uv_candidate.xml" SNAPSHOTS="$WORK_DIR/reports/alignment/kinematic_v3_20261204_131030_15762/snapshots.json"
mkdir -p "$RESPONSE_DIR"
a=0; (cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/environment_final_audit_$id" --steps 1) >"$RESPONSE_DIR/isaac.log" 2>&1 || a=$?
[[ -s "$RESPONSE_DIR/static_material.json" ]] || a=98
b=0; MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/render_probe.py" >"$RESPONSE_DIR/render.log" 2>&1 || b=$?
printf 'isaac %s\nmujoco %s\n' "$a" "$b" | tee "$RESPONSE_DIR/status.txt"
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .; echo "UPLOAD: $RESPONSE_DIR.tar.gz"
