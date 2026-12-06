#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"; export RESPONSE_DIR="$WORK_DIR/reports/alignment/left_camera_$id"; mkdir -p "$RESPONSE_DIR"
# Read only relevant source lines, no model weights or inference.
python3 "$HERE/source_scan.py" > "$RESPONSE_DIR/input_source.txt" 2>&1 || true
rc=0; (cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/left_camera_$id" --steps 1) > "$RESPONSE_DIR/isaac.log" 2>&1 || rc=$?
echo "isaac $rc" > "$RESPONSE_DIR/status.txt"
python3 "$HERE/summarize.py" "$RESPONSE_DIR" >> "$RESPONSE_DIR/status.txt" 2>&1 || true
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .; echo "UPLOAD: $RESPONSE_DIR.tar.gz"
