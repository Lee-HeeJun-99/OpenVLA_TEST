#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_hdr_audit"
export OUT="$WORK_DIR/reports/alignment/hdr_audit_$(date +%Y%m%d_%H%M%S)_$$"
export RENDER="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build/bin/render_optics_88126"
LIB="${RENDER%/bin/*}/lib/libmujoco.so.3.15.0"
MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; set +e; sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }; trap finish EXIT
printf '%s  %s\n' 694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8 "$MODEL" d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$RENDER" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$LIB" > "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256"
find "$ISAAC_SIM_ROOT" -name post_widgets.py -path '*rtx*' -exec cp {} "$OUT/rtx_post_widgets.py" \; 2>/dev/null || true
# Collect source evidence for actual readback format and pre/post-processing paths.
SRC="${RENDER%/build/bin/*}/source"
FILA="${RENDER%/bin/*}/_deps/filament-src"
{ grep -RInE 'readPixels|PixelDataFormat|PixelDataType|RGBA16F|RGB16F|RGBA32F|RGB32F|setPostProcessingEnabled|ToneMapping' "$SRC/src/render/filament" "$SRC/sample/render.cc" "$FILA/filament/include/filament/Renderer.h" "$FILA/filament/include/filament/View.h" 2>/dev/null || true; } > "$OUT/filament_readback_evidence.txt"
{ find "$ISAAC_SIM_ROOT" -iname '*hdr*' -o -iname '*tonemap*' -o -iname '*annotator*' 2>/dev/null | head -n 500 || true; } > "$OUT/isaac_hdr_paths.txt"
ir=0; "$ISAAC_SIM_ROOT/python.sh" "$HERE/isaac.py" > "$OUT/isaac.log" 2>&1 || ir=$?
mr=0; "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/mj.py" > "$OUT/mj.log" 2>&1 || mr=$?
ar=0; "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/analyze.py" > "$OUT/analyze.log" 2>&1 || ar=$?
printf 'isaac=%s\nmujoco=%s\nanalysis=%s\n' "$ir" "$mr" "$ar" > "$OUT/status.txt"
[[ $ir = 0 && $mr = 0 && $ar = 0 ]]
