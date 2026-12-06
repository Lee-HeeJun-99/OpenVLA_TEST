#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."; source configs/env.sh
ROOT="$WORK_DIR/reports/alignment"
export OUT="$ROOT/contact_stability_$(date +%Y%m%d_%H%M%S)_$$"
export CANDIDATE="$ROOT/source_aligned_20261204_143831_23576/source_aligned.xml"
mkdir -p "$OUT"
export ROOT
export REFERENCE="$ROOT/effort_audit_20261204_150030_24074/reference/isaac_grasp.json" TARGET=Cube_7cm
[[ -s "$REFERENCE" && -s "$CANDIDATE" ]] || { echo 'Missing reference or candidate' | tee "$OUT/status.txt"; exit 2; }
sha256sum "$CANDIDATE" "$REFERENCE" > "$OUT/input_hashes.txt"
run_case() {
 export MODE="$1" PHYSICS_HZ="$2" SOLVER_VARIANT="$3" RESPONSE_DIR="$OUT/$4"; mkdir -p "$RESPONSE_DIR"
 local rc=0
 "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/replay.py" >"$RESPONSE_DIR/run.log" 2>&1 || rc=$?
 echo "$4 $rc" | tee -a "$OUT/status.txt"
}
for mode in linear hold; do
 for hz in 600 1200 2400; do run_case "$mode" "$hz" base "red_${mode}_${hz}_base"; done
 run_case "$mode" 1200 implicit "red_${mode}_1200_implicit"
 run_case "$mode" 1200 converged "red_${mode}_1200_converged"
done
# Select only a candidate that passes the predeclared gates. Exact hold preferred.
python3 - "$OUT" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1]); rows=[]
for f in sorted(p.glob('red_*/comparison.json')):
 r=json.loads(f.read_text());r['case']=f.parent.name;rows.append(r)
passed=[r for r in rows if r['task_pass']]
best=min(passed,key=lambda r:(r['mode']!='hold',r['cube_rmse_mm'],r['finger_max_difference_mm'])) if passed else None
(p/'selection.json').write_text(json.dumps({'red_results':rows,'selected':best,'note':'No pass means no candidate selected. Red only for calibration; yellow and blue independent checks.'},indent=2))
if best: (p/'selected.txt').write_text(f"{best['mode']} {best['physics_hz']} {best['solver_variant']}\n")
PY
if [[ -s "$OUT/selected.txt" ]]; then
 read -r mode hz variant < "$OUT/selected.txt"
 export REFERENCE="$ROOT/rgb_validation_20261204_135034_18478/yellow/reference/isaac_grasp.json" TARGET=YellowCube
 run_case "$mode" "$hz" "$variant" yellow_validation
 export REFERENCE="$ROOT/rgb_next_20261204_140319_20480/blue_lift/reference/isaac_grasp.json" TARGET=BlueCube
 run_case "$mode" "$hz" "$variant" blue_validation
fi
tar -czf "$OUT.tar.gz" -C "$OUT" .
echo "UPLOAD: $OUT.tar.gz"
