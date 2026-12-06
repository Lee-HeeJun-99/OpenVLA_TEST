#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/lighting_mapping_$id" SOURCE="$WORK_DIR/reports/alignment/lighting_20261204_171309_34105/baseline.xml" ISAAC_LIGHTING="$WORK_DIR/reports/alignment/lighting_20261204_171309_34105/isaac_lighting.json"
render="$WORK_DIR/tools/pbr_release_20261204_170613_33630/mujoco-3.15.0/bin/render"
mkdir -p "$OUT"; trap 'tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"' EXIT
sha256sum "$SOURCE" "$ISAAC_LIGHTING" > "$OUT/source_before.sha256"
cp "$ISAAC_LIGHTING" "$OUT/isaac_lighting.json"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/prepare.py" > "$OUT/prepare.log" 2>&1
for c in baseline white_dome source_tint source_tint_repeat srgb_tint source_half source_exp_minus4 source_exp_plus4 source_linear source_aces; do
 model="$c"; [[ "$c" == source_tint_repeat ]] && model=source_tint
 [[ -f "$OUT/$model.xml" ]] || continue
 rc=0; timeout 180 "$render" "$OUT/$model.xml" "$OUT/$c.png" --backend=filament --camera=left_Camera --width=1280 --height=720 --key=pbr_diagnostic --steps=0 --geomgroup=111000 > "$OUT/$c.log" 2>&1 || rc=$?
 echo "$c $rc" >> "$OUT/status.txt"
done
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/analyze.py" > "$OUT/analysis.log" 2>&1
sha256sum -c "$OUT/source_before.sha256" > "$OUT/source_after.log"
