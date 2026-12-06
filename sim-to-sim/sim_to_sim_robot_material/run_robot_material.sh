#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/robot_material_$id" SOURCE="$WORK_DIR/reports/alignment/material_20261204_173227_35895/candidate.xml" MESH_MANIFEST="$WORK_DIR/assets/mujoco/aligned/20261204_102950_5533/meshes/manifest.json" VISUAL_NOTES="$WORK_DIR/reports/alignment/visual_20261204_104203_6926/materials.json"
render="$WORK_DIR/tools/pbr_release_20261204_170613_33630/mujoco-3.15.0/bin/render"
mkdir -p "$OUT"; trap 'tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"' EXIT
sha256sum "$SOURCE" "$MESH_MANIFEST" "$VISUAL_NOTES" > "$OUT/source_before.sha256"
( cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$OUT/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/robot_material_$id" --steps 1 ) > "$OUT/isaac.log" 2>&1
[[ -s "$OUT/bindings.json" ]]
if grep -q A0509_CONTROL_FATAL_EXCEPTION "$OUT/isaac.log"; then exit 98; fi
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/prepare.py" > "$OUT/prepare.log" 2>&1
for c in baseline candidate repeat; do
 model="$SOURCE"; [[ "$c" != baseline ]] && model="$OUT/candidate.xml"
 rc=0; timeout 180 "$render" "$model" "$OUT/$c.png" --backend=filament --camera=left_Camera --width=1280 --height=720 --key=pbr_diagnostic --steps=0 --geomgroup=111000 > "$OUT/$c.log" 2>&1 || rc=$?
 echo "$c $rc" >> "$OUT/status.txt"
done
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/analyze.py" > "$OUT/analysis.log" 2>&1
sha256sum -c "$OUT/source_before.sha256" > "$OUT/source_after.log"
