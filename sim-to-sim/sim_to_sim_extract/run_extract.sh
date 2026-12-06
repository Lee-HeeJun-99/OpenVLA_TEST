#!/usr/bin/env bash
set -euo pipefail
WORK=/home/ubuntu/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source "$WORK/configs/env.sh"
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
export ALIGN_OUT="$WORK/reports/alignment/extract_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$ALIGN_OUT/source"
cp "$ISAAC_A0509_ROOT/common.sh" "$ALIGN_OUT/source/"
cp "$ISAAC_A0509_ROOT/app/config/"*.json "$ISAAC_A0509_ROOT/app/config/"*.yaml "$ALIGN_OUT/source/"
cp "$ISAAC_A0509_ROOT/assets/a0509_urdf/urdf/a0509.urdf" "$ALIGN_OUT/source/isaac_a0509.urdf"
cp "$MUJOCO_A0509_ROOT/scene.xml" "$ALIGN_OUT/source/mujoco_scene.xml"
cp "$MUJOCO_A0509_ROOT/a0509.xml" "$ALIGN_OUT/source/mujoco_a0509.xml"
cp "$MUJOCO_GRIPPER_ROOT/2f85.xml" "$ALIGN_OUT/source/mujoco_2f85.xml"
cp "$ISAAC_A0509_ROOT/app/a0509_control/isaac_runtime.py" "$ISAAC_A0509_ROOT/app/a0509_control_app.py" "$ALIGN_OUT/source/"
if [[ -f "$WORK/logs/isaac_smoke/report.json" ]]; then cp "$WORK/logs/isaac_smoke/report.json" "$ALIGN_OUT/source/isaac_smoke_report.json"; fi
set +e
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/scripts/extract_mujoco.py" >"$ALIGN_OUT/mujoco.log" 2>&1
m=$?
( unset PYTHONPATH CONDA_PREFIX; cd "$ISAAC_SIM_ROOT"; ./python.sh "$HERE/scripts/extract_isaac.py" ) >"$ALIGN_OUT/isaac.log" 2>&1
s=$?
set -e
printf 'MuJoCo exit: %s\nIsaac exit: %s\n' "$m" "$s" | tee "$ALIGN_OUT/status.txt"
tar -czf "$ALIGN_OUT.tar.gz" -C "$(dirname "$ALIGN_OUT")" "$(basename "$ALIGN_OUT")"
echo "UPLOAD: $ALIGN_OUT.tar.gz"
[[ $m == 0 && $s == 0 ]]
