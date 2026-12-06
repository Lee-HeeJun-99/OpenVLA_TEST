#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/lighting_$id" SOURCE="$WORK_DIR/reports/alignment/pbr_20261204_170613_33630/baseline.xml"
render="$WORK_DIR/tools/pbr_release_20261204_170613_33630/mujoco-3.15.0/bin/render"
mkdir -p "$OUT"; trap 'tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"' EXIT
sha256sum "$SOURCE" > "$OUT/source_before.sha256"
a=0; (cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --smoke-test --smoke-report "$OUT/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/lighting_$id" --steps 1) > "$OUT/isaac.log" 2>&1 || a=$?
echo "isaac $a" > "$OUT/status.txt"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/prepare.py" > "$OUT/prepare.log" 2>&1
for c in baseline repeat dome_probe dome_half exposure_probe linear_probe; do
 model="$c"; [[ "$c" == repeat ]] && model=baseline
 [[ -f "$OUT/$model.xml" ]] || continue
 rc=0; timeout 180 "$render" "$OUT/$model.xml" "$OUT/$c.png" --backend=filament --camera=left_Camera --width=1280 --height=720 --key=pbr_diagnostic --steps=0 --geomgroup=111000 > "$OUT/$c.log" 2>&1 || rc=$?
 echo "$c $rc" >> "$OUT/status.txt"
done
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/analyze.py" > "$OUT/analysis.log" 2>&1
sha256sum -c "$OUT/source_before.sha256" > "$OUT/source_after.log"
