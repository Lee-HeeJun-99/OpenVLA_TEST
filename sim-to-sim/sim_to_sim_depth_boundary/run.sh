#!/usr/bin/env bash
set -euo pipefail
PACKAGE="$(cd "$(dirname "$0")" && pwd)"
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
ARCHIVE="${1:-$WORK_DIR/reports/alignment/static_depth_v2_20261206_154208_142289.tar.gz}"
OUT="$WORK_DIR/reports/alignment/depth_boundary_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$OUT"
REF=''
finish(){ rc=$?; trap - EXIT; set +e; if [[ -n "$REF" ]]; then rm -rf -- "$REF"; fi; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz.tmp" -C "$OUT" . && gzip -t "$OUT.tar.gz.tmp" && mv "$OUT.tar.gz.tmp" "$OUT.tar.gz" || exit 94; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT
sha256sum "$ARCHIVE" > "$OUT/input.sha256"
REF="$(mktemp -d "$WORK_DIR/reports/alignment/.depth_boundary.XXXXXX")"
tar -xzf "$ARCHIVE" -C "$REF" --no-same-owner --no-same-permissions
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/audit.py" "$REF" "$OUT" 2>&1 | tee "$OUT/audit.log"
