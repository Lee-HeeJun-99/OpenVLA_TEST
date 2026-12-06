#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/filament_sensor_$id"
export SOURCE="$WORK_DIR/reports/alignment/robot_material_v2_20261204_174012_36857/candidate.xml"
export REFERENCE="$WORK_DIR/reports/alignment/moving_sensor_20261204_165827_33091"
export RENDER="$WORK_DIR/tools/pbr_release_20261204_170613_33630/mujoco-3.15.0/bin/render"
mkdir -p "$OUT"
gpu_pid=""
finish(){ if [[ -n "$gpu_pid" ]]; then kill "$gpu_pid" 2>/dev/null || true; wait "$gpu_pid" 2>/dev/null || true; fi; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; }
trap finish EXIT
nvidia-smi --query-gpu=timestamp,index,memory.used,memory.total,utilization.gpu --format=csv -l 1 > "$OUT/gpu_samples.csv" 2>&1 & gpu_pid=$!
nvidia-smi > "$OUT/gpu_before.txt" 2>&1 || true
sha256sum "$SOURCE" "$RENDER" > "$OUT/source_before.sha256"
rc=0; "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/collect.py" 2>&1 | tee "$OUT/run.log" || rc=$?
sha256sum -c "$OUT/source_before.sha256" > "$OUT/source_after.log"
nvidia-smi > "$OUT/gpu_after.txt" 2>&1 || true
echo "$rc" > "$OUT/exit_code.txt"; exit "$rc"
