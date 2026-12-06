#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"; OUT="$WORK_DIR/reports/alignment/camera_sync_$id"; mkdir -p "$OUT"
for mode in original 30 60 -1; do
 export CAMERA_MODE="$mode" RESPONSE_DIR="$OUT/case_$mode"; mkdir -p "$RESPONSE_DIR"
 a=0; (cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/camera_sync_${id}_$mode" --steps 1) >"$RESPONSE_DIR/isaac.log" 2>&1 || a=$?
 echo "$mode $a" | tee -a "$OUT/status.txt"
done
python3 "$HERE/summarize.py" "$OUT" >"$OUT/summary.log" 2>&1 || echo 'summary failed' >>"$OUT/status.txt"
tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"
