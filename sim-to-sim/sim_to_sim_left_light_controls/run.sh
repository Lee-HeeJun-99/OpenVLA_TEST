#!/usr/bin/env bash
set -eo pipefail
PACKAGE="$(cd "$(dirname "$0")" && pwd)"
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build"
export RENDER="$BUILD/bin/render_optics_88126"
export OUT="$WORK_DIR/reports/alignment/left_light_controls_$(date +%Y%m%d_%H%M%S)_$$"
ARCHIVE="${1:-$WORK_DIR/reports/alignment/static_depth_v2_20261206_154208_142289.tar.gz}"
mkdir -p "$OUT"; REF=''
finish(){ rc=$?; trap - EXIT; set +e; if [[ -s "$OUT/before.sha256" ]]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi; [[ -z "$REF" ]] || rm -rf -- "$REF"; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz.tmp" -C "$OUT" . && gzip -t "$OUT.tar.gz.tmp" && mv "$OUT.tar.gz.tmp" "$OUT.tar.gz" || exit 94; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
printf '%s  %s\n' 2c89bfbdc86d2c4e2e28af0d0ffe623906a78b6985deeb8f4add05829904f528 "$ARCHIVE" > "$OUT/input.sha256"
sha256sum -c "$OUT/input.sha256"
printf '%s  %s\n' d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$RENDER" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$BUILD/lib/libmujoco.so.3.15.0" > "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256"
REF="$(mktemp -d "$WORK_DIR/reports/alignment/.left_light_controls.XXXXXX")"
tar -xzf "$ARCHIVE" -C "$REF" --no-same-owner --no-same-permissions
export S2S_CAMERA_SOURCE_EXPOSURE=1 S2S_CG_FIX=1 S2S_DITHER_OFF=1 S2S_UV_FALLBACK=1 ZERO_DELAY_MODE=experience
unset S2S_PERSIST_DIR S2S_FLOAT_TARGET S2S_SHUTTER_SECONDS
# Read-only source inventory for a separate HDR path; no rebuild or changes.
{ echo '=== Executables ==='; find "$BUILD/bin" -maxdepth 1 -type f -printf '%f %s bytes\n' | sort; echo '=== Float/HDR source references ==='; grep -RInE --include='*.cc' --include='*.h' --include='*.cpp' 'S2S_FLOAT_TARGET|RGBA32F|RGBA16F|lodepng_encode24_file|S2S_PERSIST_DIR' "${BUILD%/build}/source/sample" "${BUILD%/build}/source/src/render" 2>/dev/null || true; } > "$OUT/hdr_path_inventory.log"
{ grep -RInE --include='*.cc' --include='*.h' 'GetLightIntensity|light_intensity|light_intensities|IndirectLight|setIntensity|tone_mapping|baseColor|srgb|sRGB' "${BUILD%/build}/source/src/render/filament" 2>/dev/null || true; } > "$OUT/lighting_source_inventory.log"
# Full source excerpts for fallback and color conversion audit.
for f in support/model_lights.cc core/light.cc core/material_manager.cc core/scene_view.cc core/texture.cc; do
  { echo "=== $f ==="; cat "${BUILD%/build}/source/src/render/filament/$f"; } >> "$OUT/full_source_audit.log" 2>&1 || true
done
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/audit.py" "$REF" "$OUT" 2>&1 | tee "$OUT/audit.log"
