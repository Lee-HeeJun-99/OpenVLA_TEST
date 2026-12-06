#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_optics_closeout"
export MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
export RENDER="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build/bin/render_optics_88126"
export LIB="${RENDER%/bin/*}/lib/libmujoco.so.3.15.0"
export OUT="$WORK_DIR/reports/alignment/optics_closeout_$(date +%Y%m%d_%H%M%S)_$$" RESPONSE_DIR
RESPONSE_DIR="$OUT"
export S2S_DITHER_OFF=1 S2S_UV_FALLBACK=1 S2S_CG_FIX=1 S2S_CAMERA_SOURCE_EXPOSURE=1 ZERO_DELAY_MODE=experience
unset S2S_PERSIST_DIR
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; set +e; sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }; trap finish EXIT
printf '%s  %s\n' 694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8 "$MODEL" d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$RENDER" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$LIB" > "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256"
# Capture installed configuration evidence, not a numerical mapping inferred from images.
find "$ISAAC_SIM_ROOT" -type f \( -name '*.kit' -o -name '*.toml' -o -name '*.py' -o -name '*.json' \) -print0 | xargs -0 -r grep -inE 'tonemap/op|tonemap\.op|defaultUsdLuxVersion|Hable|Reinhard' > "$OUT/rtx_config_matches.txt" 2>/dev/null || true
rc=0; (cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$OUT/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$OUT")" --steps 1) > "$OUT/isaac.log" 2>&1 || rc=$?
echo "isaac=$rc" > "$OUT/status.txt"
pair=99; if [ "$rc" = 0 ]; then pair=0; "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/pair.py" > "$OUT/pair.log" 2>&1 || pair=$?; fi
echo "pair=$pair" >> "$OUT/status.txt"
live=0; "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/live.py" 2>&1 | tee "$OUT/live.log" || live=$?
echo "live=$live" >> "$OUT/status.txt"
[[ "$rc" = 0 && "$pair" = 0 && "$live" = 0 ]]
