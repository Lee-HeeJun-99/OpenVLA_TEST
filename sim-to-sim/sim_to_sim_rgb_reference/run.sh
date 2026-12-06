#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_rgb_reference"
ROOT="$WORK_DIR/reports/alignment/rgb_reference_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$ROOT"
export ZERO_DELAY_MODE=experience
finish(){ rc=$?; trap - EXIT; set +e; sha256sum -c "$ROOT/before.sha256" > "$ROOT/integrity.log" 2>&1 || rc=93; echo "$rc" > "$ROOT/exit_code.txt"; tar -czf "$ROOT.tar.gz" -C "$ROOT" .; echo "UPLOAD: $ROOT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
sha256sum "$ISAAC_A0509_ROOT/app/a0509_control_app.py" "$ISAAC_A0509_ROOT/assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda" "$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml" > "$ROOT/before.sha256"
for mode in baseline_a same_early separate_early cycle baseline_b; do
 d="$ROOT/$mode"; mkdir -p "$d"; rc=0
 (export OUT="$d" RESPONSE_DIR="$d" RGB_CASE="$mode"; cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$d/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$ROOT")_$mode" --steps 1) > "$d/isaac.log" 2>&1 || rc=$?
 echo "$rc" > "$d/exit_code.txt"
done
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/check.py" "$ROOT"
