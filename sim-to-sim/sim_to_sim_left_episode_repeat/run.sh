#!/usr/bin/env bash
set -eo pipefail
export PACKAGE="$(cd "$(dirname "$0")" && pwd)"
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build" SOURCE="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/source"
export OUT="$WORK_DIR/reports/alignment/left_episode_repeat_$(date +%Y%m%d_%H%M%S)_$$" ZERO_DELAY_MODE=experience S2S_ISAAC_MODE=sync
export S2S_DURATION=50 S2S_EPISODES=10 S2S_UPDATES=2 S2S_TRACE=0
export RESPONSE_DIR="$OUT"
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; set +e; if [[ -n "${MON:-}" ]]; then kill "$MON" 2>/dev/null; wait "$MON" 2>/dev/null; fi; if [[ -s "$OUT/before.sha256" ]]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz.tmp" -C "$OUT" . && gzip -t "$OUT.tar.gz.tmp" && mv "$OUT.tar.gz.tmp" "$OUT.tar.gz" || exit 94; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
printf '%s  %s\n' c224b3da066b0c859df45567f9ab63a83a6901066c8a49175a6c667b2f58bc17 "$ISAAC_A0509_ROOT/app/a0509_control_app.py" 411457fc584981f826c8dd1865ff282d1ac495254b6a9f1183fb3f87e1197ff9 "$ISAAC_A0509_ROOT/assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda" d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$BUILD/bin/render_optics_88126" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$BUILD/lib/libmujoco.so.3.15.0" > "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256"
export RENDER="$BUILD/bin/render_optics_88126" S2S_DITHER_OFF=1 S2S_UV_FALLBACK=1 S2S_CG_FIX=1 S2S_CAMERA_SOURCE_EXPOSURE=1
unset S2S_PERSIST_DIR S2S_FLOAT_TARGET S2S_SHUTTER_SECONDS
ARCHIVE="${1:-$WORK_DIR/reports/alignment/prephysics_followup_20261206_141231_132248.tar.gz}"
printf '%s  %s\n' e51baa21bdbed337855e7aab4ef8cf501a5cc0bb26568c39dcbdcb20f769b88a "$ARCHIVE" > "$OUT/reference.sha256"
sha256sum -c "$OUT/reference.sha256"
mkdir "$OUT/reference"
tar -xOzf "$ARCHIVE" ./tint.xml > "$OUT/reference/tint.xml"
tar -xOzf "$ARCHIVE" ./live/moving.json > "$OUT/reference/moving.json"
printf '%s  %s\n' 2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b "$OUT/reference/tint.xml" >> "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256"
# Reuse all archived original asset and source hashes, including textures and meshes.
tar -xOzf "$ARCHIVE" ./before.sha256 >> "$OUT/before.sha256"
sort -u "$OUT/before.sha256" -o "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256" > "$OUT/precheck.log"
# The archived XML uses absolute asset paths.
if command -v nvidia-smi >/dev/null; then
 nvidia-smi --query-gpu=timestamp,index,utilization.gpu,memory.used,temperature.gpu,power.draw --format=csv -l 1 > "$OUT/gpu.csv" 2> "$OUT/gpu.err" & MON=$!
fi
set +e
( set -e; cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$PACKAGE/probe.py" "${base_args[@]}" --render-hz 10 --physics-only-between-renders --disable-secondary-camera --headless --enable-camera --smoke-test --smoke-report "$OUT/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$OUT")" --steps 1 ) 2>&1 | tee "$OUT/isaac.log"
I=${PIPESTATUS[0]}
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/episode_summary.py" 2>&1 | tee "$OUT/isaac_summary.log"
IS=${PIPESTATUS[0]}
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/mj_repeat.py" 2>&1 | tee "$OUT/mj.log"
M=${PIPESTATUS[0]}
printf '{"isaac":%s,"isaac_summary":%s,"mj":%s}\n' "$I" "$IS" "$M" > "$OUT/phase_exit_codes.json"
set -e
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/final_summary.py"
