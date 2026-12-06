#!/usr/bin/env bash
set -euo pipefail
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
WORK=/home/ubuntu/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source "$WORK/configs/env.sh"
test -w "$DATA_DIR"
ID=$(date +%Y%m%d_%H%M%S)_$$
OUT="$WORK/assets/mujoco/aligned/$ID"
DATA="$DATA_DIR/raw/mujoco/alignment/$ID"
REPORT="$WORK/reports/alignment/build_$ID"
mkdir -p "$OUT/meshes" "$DATA" "$REPORT"
set +e
"$ISAAC_SIM_ROOT/python.sh" "$HERE/export_meshes.py" "$OUT/meshes" > "$REPORT/export.log" 2>&1
A=$?
B=125
if [[ $A == 0 ]]; then
 MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/build.py" "$OUT" "$DATA" > "$REPORT/build.log" 2>&1
 B=$?
fi
set -e
printf 'Export exit: %s\nBuild exit: %s\n' "$A" "$B" | tee "$REPORT/status.txt"
for f in "$OUT/candidate_report.json" "$OUT/scene.xml" "$OUT/meshes/manifest.json" "$DATA/left_Camera.png" "$DATA/right_Camera.png"; do [[ ! -f "$f" ]] || cp "$f" "$REPORT/"; done
tar -czf "$REPORT.tar.gz" -C "$(dirname "$REPORT")" "$(basename "$REPORT")"
echo "UPLOAD: $REPORT.tar.gz"
[[ $A == 0 && $B == 0 ]]
