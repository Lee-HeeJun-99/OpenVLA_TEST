#!/usr/bin/env bash
set -eo pipefail
export PACKAGE="$(cd "$(dirname "$0")" && pwd)"
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build" SOURCE="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/source"
export RENDER="$BUILD/bin/render_optics_88126" OUT="$WORK_DIR/reports/alignment/left_direct_audit_$(date +%Y%m%d_%H%M%S)_$$"
PAIR="${1:-$WORK_DIR/reports/alignment/left_paired_light_20261206_213916_195024.tar.gz}"
CONV="${2:-$WORK_DIR/reports/alignment/left_light_convergence_20261206_220150_196915.tar.gz}"
export OLD_USD="$WORK_DIR/reports/alignment/source_audit_20261204_143432_23108/isaac_render_inputs.json"
mkdir -p "$OUT"; REF=''
finish(){ rc=$?; trap - EXIT; set +e; if [[ -s "$OUT/before.sha256" ]]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi; [[ -z "$REF" ]] || rm -rf -- "$REF"; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz.tmp" -C "$OUT" . && gzip -t "$OUT.tar.gz.tmp" && mv "$OUT.tar.gz.tmp" "$OUT.tar.gz" || exit 94; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
printf '%s  %s\n' edc41a567a5eeee3a91e1974df37478bc223aab491218e7740db3ffcb5135905 "$PAIR" 23366a85857ff206b163342a563cf8699cfd391a9d4b7f18b756df05571a68a0 "$CONV" > "$OUT/input.sha256"
sha256sum -c "$OUT/input.sha256"
printf '%s  %s\n' d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$RENDER" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$BUILD/lib/libmujoco.so.3.15.0" > "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256"
sha256sum "$SOURCE/src/render/filament/support/model_lights.cc" "$SOURCE/src/render/filament/core/light.cc" "$SOURCE/sample/render.cc" >> "$OUT/before.sha256"
REF="$(mktemp -d "$WORK_DIR/reports/alignment/.left_direct_audit.XXXXXX")"
python3 "$PACKAGE/prepare.py" "$PAIR" "$CONV" "$REF"
export S2S_DITHER_OFF=1 S2S_UV_FALLBACK=1 S2S_CG_FIX=1 S2S_CAMERA_SOURCE_EXPOSURE=1 ZERO_DELAY_MODE=experience
unset S2S_PERSIST_DIR S2S_FLOAT_TARGET S2S_SHUTTER_SECONDS
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/audit.py" "$REF" "$OUT" 2>&1 | tee "$OUT/audit.log"
