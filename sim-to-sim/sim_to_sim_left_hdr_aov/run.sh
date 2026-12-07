#!/usr/bin/env bash
set -eo pipefail
export PACKAGE="$(cd "$(dirname "$0")" && pwd)"
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build" SOURCE="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/source"
export OUT="$WORK_DIR/reports/alignment/left_hdr_aov_$(date +%Y%m%d_%H%M%S)_$$" RENDER="$BUILD/bin/render"
LIB="$BUILD/lib/libmujoco.so.3.15.0"; REFERENCE="$BUILD/bin/render_optics_88126"; PATCH="$PWD/sim_to_sim_optics_revalidate"
ARCHIVE="${1:-$WORK_DIR/reports/alignment/static_depth_v2_20261206_154208_142289.tar.gz}"
mkdir -p "$OUT"; export REF="$OUT/reference"; mkdir -p "$REF"; patched=0
finish(){ rc=$?; trap - EXIT; set +e
 if [[ "$patched" == 1 ]]; then
  cp -a "$OUT/original_source/." "$SOURCE/" || rc=91
  cp -p "$OUT/render.original" "$RENDER" || rc=92
  cp -p "$OUT/lib.original" "$LIB" || rc=92
 fi
 if [[ -s "$OUT/before.sha256" ]]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi
 if [[ "$rc" != 91 && "$rc" != 92 && "$rc" != 93 ]]; then rm -f "$OUT/render.original" "$OUT/lib.original"; fi
 echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz.tmp" -C "$OUT" . && gzip -t "$OUT.tar.gz.tmp" && mv "$OUT.tar.gz.tmp" "$OUT.tar.gz" || exit 94; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
printf '%s  %s\n' 2c89bfbdc86d2c4e2e28af0d0ffe623906a78b6985deeb8f4add05829904f528 "$ARCHIVE" d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$REFERENCE" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$LIB" > "$OUT/input.sha256"
sha256sum -c "$OUT/input.sha256"
for f in patch.py float_patch.py targets.json float_hashes.json; do test -s "$PATCH/$f"; done
sha256sum "$PATCH/"{patch.py,float_patch.py,targets.json,float_hashes.json} > "$OUT/patch_inputs.sha256"
files=(sample/render.cc src/render/filament/core/texture.cc src/render/filament/core/render_target.cc src/render/filament/core/scene_view.cc src/render/filament/support/model_objects.cc)
paths=(); for f in "${files[@]}"; do paths+=("$SOURCE/$f"); done
sha256sum "$RENDER" "$LIB" "$REFERENCE" "${paths[@]}" "$ISAAC_A0509_ROOT/app/a0509_control_app.py" "$ISAAC_A0509_ROOT/assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda" > "$OUT/before.sha256"
export ZERO_DELAY_MODE=experience S2S_DITHER_OFF=1 S2S_UV_FALLBACK=1 S2S_CG_FIX=1 S2S_CAMERA_SOURCE_EXPOSURE=1 S2S_ISAAC_MODE=fixed RESPONSE_DIR="$OUT"
unset S2S_PERSIST_DIR S2S_FLOAT_TARGET S2S_SHUTTER_SECONDS
python3 "$PACKAGE/prepare.py" "$ARCHIVE"
( cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$PACKAGE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$OUT/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$OUT")" --steps 1 ) 2>&1 | tee "$OUT/isaac_capture.log"
python3 - "$OUT/fresh_capture.json" <<'PY'
import json,sys
r=json.load(open(sys.argv[1])); assert len(r)==9 and all(x['physics_ticks']==0 and set(x['views'])=={'left_Camera'} for x in r)
PY
mkdir -p "$OUT/original_source"
for f in "${files[@]}"; do mkdir -p "$OUT/original_source/$(dirname "$f")"; cp -p "$SOURCE/$f" "$OUT/original_source/$f"; done
cp -p "$RENDER" "$OUT/render.original"; cp -p "$LIB" "$OUT/lib.original"; patched=1
python3 "$PATCH/patch.py"; python3 "$PATCH/float_patch.py"
cmake --build "$BUILD" --target render -j4 2>&1 | tee "$OUT/build.log"
sha256sum "$RENDER" "$LIB" > "$OUT/diagnostic_binary.sha256"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/compare.py" 2>&1 | tee "$OUT/compare.log"
