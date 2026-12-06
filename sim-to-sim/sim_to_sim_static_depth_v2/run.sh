#!/usr/bin/env bash
set -eo pipefail
export PACKAGE="$(cd "$(dirname "$0")" && pwd)"
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build"
export MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
export RENDER="$BUILD/bin/render_optics_88126"
export OUT="$WORK_DIR/reports/alignment/static_depth_v2_$(date +%Y%m%d_%H%M%S)_$$"
ARCHIVE="${1:-$WORK_DIR/reports/alignment/prephysics_20261206_125819_121626.tar.gz}"
mkdir -p "$OUT"; REF=''
finish(){ rc=$?; trap - EXIT; set +e; if [[ -s "$OUT/before.sha256" ]]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi; [[ -z "$REF" ]] || rm -rf -- "$REF"; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz.tmp" -C "$OUT" . && gzip -t "$OUT.tar.gz.tmp" && mv "$OUT.tar.gz.tmp" "$OUT.tar.gz" || exit 94; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
printf '%s  %s\n' 4bb77e80ed3c97cf25ee270d393f9f94d8ee70dac321081daf4f11965ef076bb "$ARCHIVE" > "$OUT/reference_archive.sha256"
sha256sum -c "$OUT/reference_archive.sha256" | tee "$OUT/reference_archive.log"
REF="$(mktemp -d "$WORK_DIR/reports/alignment/.static_alignment_reference.XXXXXX")"; export REF
tar -xzf "$ARCHIVE" -C "$REF" --no-same-owner --no-same-permissions
cp "$REF/tint.xml" "$OUT/tint.xml"
cp "$REF/prephysics_summary.json" "$OUT/previous_prephysics_summary.json"
printf '%s  %s\n' 694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8 "$MODEL" d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$RENDER" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$BUILD/lib/libmujoco.so.3.15.0" 2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b "$OUT/tint.xml" > "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256" | tee "$OUT/precheck.log"
export ZERO_DELAY_MODE=experience S2S_DITHER_OFF=1 S2S_UV_FALLBACK=1 S2S_CG_FIX=1 S2S_CAMERA_SOURCE_EXPOSURE=1 PAIR_MODE=rgb
unset S2S_PERSIST_DIR S2S_FLOAT_TARGET S2S_SHUTTER_SECONDS
python3 "$PACKAGE/reference_check.py" > "$OUT/reference_check.log" 2>&1
python3 "$PACKAGE/prepare.py"
export RESPONSE_DIR="$OUT" PAIR_IMAGES="$OUT" S2S_ISAAC_MODE=fixed
(
 cd "$ISAAC_A0509_ROOT"; source common.sh
 "$ISAAC_SIM_ROOT/python.sh" "$PACKAGE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$OUT/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$OUT")" --steps 1
) 2>&1 | tee "$OUT/isaac_capture.log"
python3 - "$OUT/fresh_capture.json" <<'CHECK'
import json,sys
from pathlib import Path
p=Path(sys.argv[1]); assert p.is_file(), 'Isaac capture did not produce manifest; comparison blocked'
a=json.loads(p.read_text()); assert len(a)==9 and all(x['physics_ticks']==0 and len(x['views'])==2 for x in a), 'Incomplete capture; comparison blocked'
CHECK
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/compare.py" 2>&1 | tee "$OUT/compare.log"

"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/depth_compare.py" 2>&1 | tee "$OUT/depth_compare.log"
