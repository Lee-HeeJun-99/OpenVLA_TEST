#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
export CANDIDATE="$WORK_DIR/assets/mujoco/aligned/20261204_102950_5533/scene.xml"
test -f "$CANDIDATE"
test -w "$DATA_DIR"
id="$(date +%Y%m%d_%H%M%S)_$$"
export VALIDATE_DIR="$WORK_DIR/reports/alignment/validate_$id"
export VALIDATE_IMAGE_DIR="$DATA_DIR/raw/mujoco/alignment/validate_$id"
mkdir -p "$VALIDATE_DIR" "$VALIDATE_IMAGE_DIR"
set +e
(
 cd "$ISAAC_A0509_ROOT"
 source common.sh
 "$ISAAC_SIM_ROOT/python.sh" "$HERE/isaac_probe.py" "${base_args[@]}" \
 --output-root "$VALIDATE_IMAGE_DIR/isaac_data" --headless --enable-camera \
 --capture-camera-preview --camera-preview-dir "$VALIDATE_IMAGE_DIR" \
 --smoke-test --smoke-report "$VALIDATE_DIR/isaac_smoke.json" --steps 360
) >"$VALIDATE_DIR/isaac.log" 2>&1
a=$?
if [[ "$a" -eq 0 ]] && { [[ ! -s "$VALIDATE_DIR/isaac_probe.json" ]] || [[ ! -s "$VALIDATE_DIR/isaac_smoke.json" ]] || grep -q A0509_CONTROL_FATAL_EXCEPTION "$VALIDATE_DIR/isaac.log"; }; then
 a=98
fi
b=99
if [[ "$a" -eq 0 ]]; then
 MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/mujoco_probe.py" >"$VALIDATE_DIR/mujoco.log" 2>&1
 b=$?
 if [[ "$b" -eq 0 && ! -s "$VALIDATE_DIR/mujoco_probe.json" ]]; then b=98; fi
fi
printf 'Isaac exit: %s\nMuJoCo exit: %s\n' "$a" "$b" | tee "$VALIDATE_DIR/status.txt"
set -e
tar -czf "$VALIDATE_DIR.tar.gz" -C "$VALIDATE_DIR" .
shopt -s nullglob
imgs=("$VALIDATE_IMAGE_DIR"/*.png)
if ((${#imgs[@]})); then
 names=(); for f in "${imgs[@]}"; do names+=("$(basename "$f")"); done
 tar -czf "$VALIDATE_DIR.tar.gz" -C "$VALIDATE_DIR" . -C "$VALIDATE_IMAGE_DIR" "${names[@]}"
fi
echo "UPLOAD: $VALIDATE_DIR.tar.gz"
if [[ "$a" -ne 0 || "$b" -ne 0 ]]; then exit 1; fi
