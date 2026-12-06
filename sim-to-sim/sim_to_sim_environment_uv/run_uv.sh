#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export RESPONSE_DIR="$WORK_DIR/reports/alignment/environment_uv_$id" CANDIDATE="$WORK_DIR/reports/alignment/environment_20261204_153216_26124/environment_candidate.xml" GEOMETRY_REPORT="$WORK_DIR/reports/alignment/environment_geometry_20261204_153724_26638" MESH_MANIFEST="$WORK_DIR/assets/mujoco/aligned/20261204_102950_5533/meshes/manifest.json"
mkdir -p "$RESPONSE_DIR"
set +e
( cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/environment_uv_$id" --steps 1 ) >"$RESPONSE_DIR/isaac.log" 2>&1
a=$?; if [[ ! -s "$RESPONSE_DIR/collision_source.json" ]] || grep -q A0509_CONTROL_FATAL_EXCEPTION "$RESPONSE_DIR/isaac.log"; then a=98; fi
b=99
if [[ "$a" == 0 ]]; then MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/build.py" >"$RESPONSE_DIR/build.log" 2>&1; b=$?; fi
printf 'Isaac exit: %s\nBuild exit: %s\n' "$a" "$b" | tee "$RESPONSE_DIR/status.txt"
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .; echo "UPLOAD: $RESPONSE_DIR.tar.gz"
[[ "$a" == 0 && "$b" == 0 ]]
