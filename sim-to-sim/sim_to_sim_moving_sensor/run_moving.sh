#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"; export RESPONSE_DIR="$WORK_DIR/reports/alignment/moving_sensor_$id"
export CANDIDATE="$WORK_DIR/reports/alignment/environment_uv_20261204_154441_27128/environment_uv_candidate.xml"
export ZERO_DELAY_MODE=experience
mkdir -p "$RESPONSE_DIR"
rc=0; (cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/moving_sensor_$id" --steps 1) > "$RESPONSE_DIR/isaac.log" 2>&1 || rc=$?
echo "isaac $rc" | tee "$RESPONSE_DIR/status.txt"
if [[ "$rc" == 0 && -s "$RESPONSE_DIR/isaac_frames.json" ]]; then
  mc=0; MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/mujoco_collect.py" > "$RESPONSE_DIR/mujoco.log" 2>&1 || mc=$?
  echo "mujoco $mc" | tee -a "$RESPONSE_DIR/status.txt"
  if [[ -s "$RESPONSE_DIR/mujoco_frames.json" ]]; then "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/compare.py" "$RESPONSE_DIR" >> "$RESPONSE_DIR/status.txt" 2>&1 || echo 'comparison failed' >> "$RESPONSE_DIR/status.txt"; fi
fi
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .; echo "UPLOAD: $RESPONSE_DIR.tar.gz"
