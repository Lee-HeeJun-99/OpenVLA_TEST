#!/usr/bin/env bash
set -euo pipefail
PACKAGE="$(cd "$(dirname "$0")" && pwd)"
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export OUT="$WORK_DIR/reports/alignment/left_material_trace_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; set +e; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz.tmp" -C "$OUT" . && gzip -t "$OUT.tar.gz.tmp" && mv "$OUT.tar.gz.tmp" "$OUT.tar.gz" || exit 94; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT
python3 "$PACKAGE/audit.py" "$WORK_DIR" "$OUT" 2>&1 | tee "$OUT/audit.log"
