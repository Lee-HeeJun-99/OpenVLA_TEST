#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/robot_material_v2_$id" SOURCE="$WORK_DIR/reports/alignment/material_20261204_173227_35895/candidate.xml" MESH_MANIFEST="$WORK_DIR/assets/mujoco/aligned/20261204_102950_5533/meshes/manifest.json" VISUAL_NOTES="$WORK_DIR/reports/alignment/visual_20261204_104203_6926/materials.json"
render="$WORK_DIR/tools/pbr_release_20261204_170613_33630/mujoco-3.15.0/bin/render"
mkdir -p "$OUT"; trap 'tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"' EXIT
sha256sum "$SOURCE" "$MESH_MANIFEST" "$VISUAL_NOTES" > "$OUT/source_before.sha256"
PREV="$WORK_DIR/reports/alignment/robot_material_20261204_173707_36234"
cp "$PREV/bindings.json" "$OUT/bindings.json"
sha256sum "$PREV/bindings.json" > "$OUT/bindings_sha256.txt"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/prepare.py" > "$OUT/prepare.log" 2>&1
for c in baseline candidate repeat; do
 model="$SOURCE"; [[ "$c" != baseline ]] && model="$OUT/candidate.xml"
 rc=0; timeout 180 "$render" "$model" "$OUT/$c.png" --backend=filament --camera=left_Camera --width=1280 --height=720 --key=pbr_diagnostic --steps=0 --geomgroup=111000 > "$OUT/$c.log" 2>&1 || rc=$?
 echo "$c $rc" >> "$OUT/status.txt"
done
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/analyze.py" > "$OUT/analysis.log" 2>&1
sha256sum -c "$OUT/source_before.sha256" > "$OUT/source_after.log"

"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python -c 'import json,os,pathlib; p=pathlib.Path(os.environ["OUT"]); r=json.loads((p/"robot_material_report.json").read_text()); s=json.loads((p/"summary.json").read_text()); assert r["applied"]==36 and r["unresolved"]==0 and r["physics_arrays_unchanged"], r["applied"]; assert all(k in s and "sha256" in s[k] for k in ("baseline","candidate","repeat")); assert s["candidate"]["sha256"]==s["repeat"]["sha256"]; print("MATERIAL_MAPPING_PASS (not BRDF equivalence)")' > "$OUT/gate.log" 2>&1
