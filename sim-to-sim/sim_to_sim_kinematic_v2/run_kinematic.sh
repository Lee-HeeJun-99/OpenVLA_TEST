#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/visual_20261204_104203_6926/scene.xml"
test -f "$CANDIDATE"; test -w "$DATA_DIR"
id="$(date +%Y%m%d_%H%M%S)_$$"
export RESPONSE_DIR="$WORK_DIR/reports/alignment/kinematic_v2_$id"
export PAIR_IMAGES="$DATA_DIR/raw/paired/kinematic_v2_$id"
mkdir -p "$RESPONSE_DIR" "$PAIR_IMAGES"
set +e
(
 cd "$ISAAC_A0509_ROOT"
 source common.sh
 "$ISAAC_SIM_ROOT/python.sh" "$HERE/isaac_grasp.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/kinematic_v2_$id" --steps 1
) >"$RESPONSE_DIR/isaac.log" 2>&1
a=$?
if [[ "$a" == 0 ]] && { [[ ! -s "$RESPONSE_DIR/isaac_grasp.json" ]] || grep -q A0509_CONTROL_FATAL_EXCEPTION "$RESPONSE_DIR/isaac.log"; }; then a=98; fi
b=99
if [[ "$a" == 0 && -s "$RESPONSE_DIR/snapshots.json" ]]; then
 MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/replay.py" >"$RESPONSE_DIR/mujoco.log" 2>&1
 b=$?
 if [[ "$b" == 0 && ! -s "$RESPONSE_DIR/replay.json" ]]; then b=98; fi
fi
printf 'Isaac exit: %s\nMuJoCo exit: %s\n' "$a" "$b" | tee "$RESPONSE_DIR/status.txt"
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" . -C "$PAIR_IMAGES" .
echo "UPLOAD: $RESPONSE_DIR.tar.gz"
[[ "$a" == 0 && "$b" == 0 ]]
