#!/usr/bin/env bash
set -eo pipefail
PACKAGE="$(cd "$(dirname "$0")" && pwd)"; export PACKAGE
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build" SOURCE="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/source"
export MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
export ROOT="$WORK_DIR/reports/alignment/prephysics_$(date +%Y%m%d_%H%M%S)_$$"; export OUT="$ROOT"
REFERENCE="$BUILD/bin/render_optics_88126"; export RENDER="$REFERENCE"; LIB="$BUILD/lib/libmujoco.so.3.15.0"; ORIGINAL_RENDER="$BUILD/bin/render"
export ISAAC_USD="$ISAAC_A0509_ROOT/assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda"
export ZERO_DELAY_MODE=experience S2S_DITHER_OFF=1 S2S_UV_FALLBACK=1 S2S_CG_FIX=1 S2S_CAMERA_SOURCE_EXPOSURE=1 S2S_LIVE_FRAMES=600
unset S2S_PERSIST_DIR S2S_FLOAT_TARGET S2S_SHUTTER_SECONDS
mkdir -p "$ROOT"; exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
finish(){
 rc=$?; trap - EXIT; set +e
 if [[ -d "$ROOT/source_backup" ]]; then cp -a "$ROOT/source_backup/." "$SOURCE/" || rc=91; fi
 if [[ -f "$ROOT/render.original" ]]; then cp -p "$ROOT/render.original" "$ORIGINAL_RENDER" && rm "$ROOT/render.original" || rc=92; fi
 if [[ -f "$ROOT/lib.original" ]]; then cp -p "$ROOT/lib.original" "$LIB" && rm "$ROOT/lib.original" || rc=92; fi
 if [[ -s "$ROOT/before.sha256" ]]; then
   if sha256sum -c "$ROOT/before.sha256" > "$ROOT/integrity.log" 2>&1; then touch "$ROOT/integrity.ok"; else touch "$ROOT/integrity.failed"; rc=93; fi
 fi
 summary_rc=0; python3 "$PACKAGE/summarize.py" > "$ROOT/summary.log" 2>&1 || summary_rc=$?
 [[ "$rc" != 0 ]] || rc=$summary_rc
 echo "$rc" > "$ROOT/exit_code.txt"
 # Archive validation before upload. Never claim success when gzip/tar is incomplete.
 tar -czf "$ROOT.tar.gz.tmp" -C "$ROOT" . && gzip -t "$ROOT.tar.gz.tmp" && tar -tzf "$ROOT.tar.gz.tmp" >/dev/null && mv "$ROOT.tar.gz.tmp" "$ROOT.tar.gz" || { echo "ARCHIVE FAILED: $ROOT" >&2; exit 94; }
 sha256sum "$ROOT.tar.gz" > "$ROOT.tar.gz.sha256"; echo "UPLOAD: $ROOT.tar.gz"; cat "$ROOT/summary.log"; exit "$rc"
}
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
: > "$ROOT/phase_status.tsv"
# Known immutable source baseline, from earlier uploaded before.sha256 and selected Tint XML hash.
cat > "$ROOT/before.sha256" <<EOF
694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8  $MODEL
d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e  $REFERENCE
a855fef01d07eb72f2bef82ad7848adfb762656c199623424bc950b04cbdb460  $ORIGINAL_RENDER
bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b  $LIB
e573b7d3fdf8491bf33c9f8025f56ddb416a0ae95e16e9ab63799dc371335375  $SOURCE/sample/render.cc
0c03dde17cdf8831cf6573dfae6c436918ff12032ede68c0a6e1289d431dc2bf  $SOURCE/src/render/filament/core/texture.cc
2282ec3bc8f847836ba29af89198fd0eac67ac97566d871cd88d1ad14f77fea3  $SOURCE/src/render/filament/core/render_target.cc
1fe867f7371b44e56bd46dc76f267e32d97978b777803f8621fa53164fea4b7a  $SOURCE/src/render/filament/core/scene_view.cc
c900cab59a1e7e5c1f669dee308051a5b2c3667d9ae803aa6083f1c30a82ffc2  $SOURCE/src/render/filament/support/model_objects.cc
c224b3da066b0c859df45567f9ab63a83a6901066c8a49175a6c667b2f58bc17  $ISAAC_A0509_ROOT/app/a0509_control_app.py
411457fc584981f826c8dd1865ff282d1ac495254b6a9f1183fb3f87e1197ff9  $ISAAC_USD
EOF
sha256sum -c "$ROOT/before.sha256" | tee "$ROOT/precheck.log"
python3 "$PACKAGE/hash_inputs.py" model
run_phase(){ local name="$1" rc=0; shift; echo "=== $name ==="; "$@" > "$ROOT/$name.log" 2>&1 || rc=$?; printf '%s\t%s\n' "$name" "$rc" >> "$ROOT/phase_status.tsv"; echo "$name: $rc"; return 0; }
conda_py(){ "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$@"; }
isaac_phase(){ local mode="$1" dir="$2" task="${3:-red}" hdr="${4:-1}"; mkdir -p "$dir"; (
 export OUT="$dir" RESPONSE_DIR="$dir" PAIR_IMAGES="$dir" S2S_ISAAC_MODE="$mode" POSE_TASK="$task" POSE_HDR="$hdr"
 cd "$ISAAC_A0509_ROOT"; source common.sh
 "$ISAAC_SIM_ROOT/python.sh" "$PACKAGE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$dir/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$ROOT")_$(basename "$dir")" --steps 1
 ); }
run_phase candidate conda_py "$PACKAGE/candidates.py"
[[ -s "$ROOT/candidate_manifest.json" && -f "$ROOT/tint.xml" ]] || exit 2
printf '%s  %s\n' 2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b "$ROOT/tint.xml" >> "$ROOT/before.sha256"
sha256sum -c "$ROOT/before.sha256" > "$ROOT/precheck_full.log"
run_phase isaac_audit isaac_phase audit "$ROOT/isaac_audit"
if [[ -f "$ROOT/isaac_audit/isaac_source.json" ]]; then run_phase dependency_snapshot python3 "$PACKAGE/hash_inputs.py" source; fi
run_phase static_checks conda_py "$PACKAGE/audit_mj.py"
run_phase pose_red_rgb isaac_phase pose "$ROOT/pose_red_rgb" red 0
for t in red yellow blue; do run_phase "pose_$t" isaac_phase pose "$ROOT/pose_$t" "$t" 1; done
export PAIR_MODE=rgb
run_phase pair_rgb conda_py "$PACKAGE/pair_poses.py"
mkdir -p "$ROOT/live"
# Test the actual selected Tint with the verified production-style RGB binary, not an old Baseline or Light candidate.
run_phase live env OUT="$ROOT/live" MODEL="$ROOT/tint.xml" "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/live.py"
run_phase sync_isaac isaac_phase sync "$ROOT/sync_isaac"
if [[ -s "$ROOT/sync_isaac/isaac_frames.json" ]]; then run_phase sync_isaac_eval conda_py "$PACKAGE/sync_eval.py" "$ROOT"; fi
if [[ -s "$ROOT/live/moving.json" ]]; then run_phase sync_mujoco conda_py "$PACKAGE/sync_mj.py"; fi
run_phase vla_inventory python3 "$PACKAGE/vla_inventory.py"
# Diagnostic float output is compiled only after all actual RGB/live tests.
# Old source and binary restoration is handled on every normal/interrupt exit.
if [[ -s "$ROOT/paired_rgb.json" ]]; then
 cp -p "$ORIGINAL_RENDER" "$ROOT/render.original"; cp -p "$LIB" "$ROOT/lib.original"
 python3 "$PACKAGE/patch.py"; python3 "$PACKAGE/float_patch.py"
 run_phase build_float cmake --build "$BUILD" --target render -j4
 if grep -Fxq $'build_float\t0' "$ROOT/phase_status.tsv"; then
  export RENDER="$ORIGINAL_RENDER" PAIR_MODE=hdr
  sha256sum "$RENDER" "$LIB" > "$ROOT/diagnostic_binary.sha256"
  run_phase pair_hdr conda_py "$PACKAGE/pair_poses.py"
 fi
fi
# EXIT trap restores files, independently checks hashes, evaluates gates, and archives evidence.
