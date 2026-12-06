#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_hdr_capture"
export OUT="$WORK_DIR/reports/alignment/hdr_capture_$(date +%Y%m%d_%H%M%S)_$$"
RENDER="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build/bin/render_optics_88126"
LIB="${RENDER%/bin/*}/lib/libmujoco.so.3.15.0"
MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; set +e; sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }; trap finish EXIT
printf '%s  %s\n' 694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8 "$MODEL" d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$RENDER" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$LIB" > "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256"
SRC="${RENDER%/build/bin/*}/source"; FILA="${RENDER%/bin/*}/_deps/filament-src"
mkdir -p "$OUT/source/mujoco" "$OUT/source/filament"
for f in src/render/filament/core/{render_target.cc,render_target.h,scene_view.cc,scene_view.h,texture.cc,texture.h} sample/render.cc; do if [[ -f "$SRC/$f" ]]; then (cd "$SRC"; cp --parents "$f" "$OUT/source/mujoco"); fi; done
# Preserve complete local implementation files needed to plan a float target, not only matching lines.
(cd "$SRC"; find src/render/filament include -type f \( -name '*.cc' -o -name '*.h' \) -print0 | xargs -0 -r grep -lZE 'mjrfRenderTarget|mjrfRenderRequest|mjrf_readPixels|mjrf_waitForFrame|RGBA16F' | xargs -0 -r cp --parents -t "$OUT/source/mujoco") || true
(cd "$FILA"; for f in filament/src/details/Renderer.cpp filament/src/Renderer.cpp filament/src/PostProcessManager.cpp filament/src/details/View.cpp filament/include/filament/{Renderer,View,Texture,RenderTarget,Camera}.h; do [[ ! -f "$f" ]] || cp --parents "$f" "$OUT/source/filament"; done)
(cd "$FILA"; git rev-parse HEAD) > "$OUT/filament_commit.txt" 2>&1 || true
(cd "$SRC"; git rev-parse HEAD) > "$OUT/mujoco_commit.txt" 2>&1 || true
"$ISAAC_SIM_ROOT/python.sh" "$HERE/isaac.py" > "$OUT/isaac.log" 2>&1
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/check.py" | tee "$OUT/check.log"
