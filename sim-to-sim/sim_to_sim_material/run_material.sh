#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/material_$id" SOURCE="$WORK_DIR/reports/alignment/lighting_mapping_20261204_172406_35297/source_tint.xml" ISAAC_MATERIAL="$WORK_DIR/reports/alignment/environment_20261204_153216_26124/isaac_render_inputs.json"
render="$WORK_DIR/tools/pbr_release_20261204_170613_33630/mujoco-3.15.0/bin/render"
mkdir -p "$OUT"; trap 'tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"' EXIT
sha256sum "$SOURCE" "$ISAAC_MATERIAL" > "$OUT/source_before.sha256"

"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/prepare.py" > "$OUT/prepare.log" 2>&1
for c in baseline repeat candidate specular_zero specular_one; do
 model="$c"; [[ "$c" == repeat ]] && model=baseline
 [[ -f "$OUT/$model.xml" ]] || continue
 rc=0; timeout 180 "$render" "$OUT/$model.xml" "$OUT/$c.png" --backend=filament --camera=left_Camera --width=1280 --height=720 --key=pbr_diagnostic --steps=0 --geomgroup=111000 > "$OUT/$c.log" 2>&1 || rc=$?
 echo "$c $rc" >> "$OUT/status.txt"
done
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/analyze.py" > "$OUT/analysis.log" 2>&1
sha256sum -c "$OUT/source_before.sha256" > "$OUT/source_after.log"
