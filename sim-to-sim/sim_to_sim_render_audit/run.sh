#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_render_audit"
export AUDIT_BASE="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541"
export AUDIT_OLD="$WORK_DIR/reports/alignment/filament_sensor_20261204_174443_37099"
export AUDIT_BIN="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build/bin/render"
export OUT="$WORK_DIR/reports/alignment/render_audit_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$OUT"
finish(){ rc=$?; echo "$rc" > "$OUT/exit_code.txt"; sha256sum -c "$OUT/before.sha256" > "$OUT/hash_check.log" 2>&1 || true; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; }
trap finish EXIT
sha256sum "$AUDIT_BIN" "$AUDIT_BASE/benchmark.xml" "$AUDIT_BASE/environment_candidate.xml" "$AUDIT_OLD/frames.json" > "$OUT/before.sha256"
SRC="${AUDIT_BIN%/build/bin/render}/source"
{ grep -nEi 'texcoord|uv0|attribute|material|mesh' "$SRC/src/render/filament/support/model_objects.cc" "$SRC/src/render/filament/support/model_renderables.cc" "$SRC/src/render/filament/support/mesh_util.cc" || true; grep -A45 'enum class VertexAttribute' "${AUDIT_BIN%/bin/render}/_deps/filament-src/filament/include/filament/VertexBuffer.h" || true; } > "$OUT/source_notes.txt"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/audit.py" 2>&1 | tee "$OUT/run.log"
