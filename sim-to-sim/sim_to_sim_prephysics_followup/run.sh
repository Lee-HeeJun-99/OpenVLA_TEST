#!/usr/bin/env bash
set -eo pipefail
PACKAGE="$(cd "$(dirname "$0")" && pwd)"; export PACKAGE
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build" SOURCE="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/source"
export MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
export ROOT="$WORK_DIR/reports/alignment/prephysics_followup_$(date +%Y%m%d_%H%M%S)_$$"; export OUT="$ROOT"
ARCHIVE="${1:-$WORK_DIR/reports/alignment/prephysics_20261206_125819_121626.tar.gz}"
ARCHIVE="$(realpath -m "$ARCHIVE")"
export RENDER="$BUILD/bin/render_optics_88126"; ORIGINAL_RENDER="$BUILD/bin/render"; LIB="$BUILD/lib/libmujoco.so.3.15.0"
export ZERO_DELAY_MODE=experience S2S_DITHER_OFF=1 S2S_UV_FALLBACK=1 S2S_CG_FIX=1 S2S_CAMERA_SOURCE_EXPOSURE=1 PAIR_MODE=rgb
unset S2S_PERSIST_DIR S2S_FLOAT_TARGET S2S_SHUTTER_SECONDS
mkdir -p "$ROOT"; exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
: > "$ROOT/phase_status.tsv"; REF=''; MON_PID=''; SYS_PID=''
stop_monitor(){
  if [[ -n "$MON_PID" ]]; then kill "$MON_PID" 2>/dev/null || true; wait "$MON_PID" 2>/dev/null || true; MON_PID=''; fi
  if [[ -n "$SYS_PID" ]]; then kill "$SYS_PID" 2>/dev/null || true; wait "$SYS_PID" 2>/dev/null || true; SYS_PID=''; fi
}
finish(){
 rc=$?; trap - EXIT; set +e
 stop_monitor
 if [[ -d "$ROOT/source_backup" ]]; then cp -a "$ROOT/source_backup/." "$SOURCE/" || rc=91; fi
 if [[ -f "$ROOT/render.original" ]]; then cp -p "$ROOT/render.original" "$ORIGINAL_RENDER" && rm "$ROOT/render.original" || rc=92; fi
 if [[ -f "$ROOT/lib.original" ]]; then cp -p "$ROOT/lib.original" "$LIB" && rm "$ROOT/lib.original" || rc=92; fi
 if [[ -s "$ROOT/before.sha256" ]]; then
   if sha256sum -c "$ROOT/before.sha256" > "$ROOT/integrity.log" 2>&1; then touch "$ROOT/integrity.ok"; else touch "$ROOT/integrity.failed"; rc=93; fi
 fi
 if [[ -n "$REF" && "$REF" == "$WORK_DIR"/reports/alignment/.prephysics_repair_reference.* ]]; then rm -rf -- "$REF"; fi
 summary_rc=0; python3 "$PACKAGE/summarize.py" > "$ROOT/summary.log" 2>&1 || summary_rc=$?
 [[ "$rc" != 0 ]] || rc=$summary_rc
 echo "$rc" > "$ROOT/exit_code.txt"
 tar -czf "$ROOT.tar.gz.tmp" -C "$ROOT" . && gzip -t "$ROOT.tar.gz.tmp" && tar -tzf "$ROOT.tar.gz.tmp" >/dev/null && mv "$ROOT.tar.gz.tmp" "$ROOT.tar.gz" || { echo "ARCHIVE FAILED: $ROOT" >&2; exit 94; }
 sha256sum "$ROOT.tar.gz" > "$ROOT.tar.gz.sha256"; echo "UPLOAD: $ROOT.tar.gz"; cat "$ROOT/summary.log"; exit "$rc"
}
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
run_phase(){ local name="$1" code=0; shift; echo "=== $name ==="; "$@" > "$ROOT/$name.log" 2>&1 || code=$?; printf '%s\t%s\n' "$name" "$code" >> "$ROOT/phase_status.tsv"; echo "$name: $code"; return 0; }
phase_ok(){ grep -Fxq "$1"$'\t0' "$ROOT/phase_status.tsv"; }
conda_py(){ "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$@"; }
# Exact historical archive; refuse to substitute other results.
printf '%s  %s\n' 4bb77e80ed3c97cf25ee270d393f9f94d8ee70dac321081daf4f11965ef076bb "$ARCHIVE" > "$ROOT/reference_archive.sha256"
sha256sum -c "$ROOT/reference_archive.sha256" | tee "$ROOT/reference_archive.log"
REPAIR_ARCHIVE="$WORK_DIR/reports/alignment/prephysics_repair_20261206_134704_127348.tar.gz"
if [[ -f "$REPAIR_ARCHIVE" ]]; then printf '%s  %s\n' 4098691233725d8c63c87ebc37f96e4c7d9517ad18e1e84c4aed3db17d0ec808 "$REPAIR_ARCHIVE" | sha256sum -c > "$ROOT/repair_archive.log"; else echo "prior repair archive not present; original prephysics is mandatory" > "$ROOT/repair_archive.log"; fi
REF="$(mktemp -d "$WORK_DIR/reports/alignment/.prephysics_repair_reference.XXXXXX")"; export REF
tar -xzf "$ARCHIVE" -C "$REF" --no-same-owner --no-same-permissions
# All previously recorded dependency hashes are checked, except the old Tint copy is replaced by an exact archived copy.
cp "$REF/prephysics_summary.json" "$ROOT/previous_prephysics_summary.json"
cp "$REF/tint.xml" "$ROOT/tint.xml"
awk '$1!="2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b"' "$REF/before.sha256" > "$ROOT/before.sha256"
printf '%s  %s\n' 2aa6f4798cb28e46c8da37a8ac8385d737134ae582bcbb43a8918117a7ec426b "$ROOT/tint.xml" >> "$ROOT/before.sha256"
sha256sum -c "$ROOT/before.sha256" > "$ROOT/precheck.log"
run_phase reference_check python3 "$PACKAGE/reference_check.py"
phase_ok reference_check || exit 2
# Fixed-state RGB ablations use the verified original production-style renderer, before any diagnostic build.
run_phase hdr_archive_audit conda_py "$PACKAGE/hdr_archive_audit.py"
run_phase material_inventory python3 "$PACKAGE/material_inventory.py"
# Re-run only Isaac synchronization with the independent coded marker. No HDR is attached to the original RGB product.
isaac_sync(){ mkdir -p "$ROOT/sync_isaac"; (
 export OUT="$ROOT/sync_isaac" RESPONSE_DIR="$ROOT/sync_isaac" PAIR_IMAGES="$ROOT/sync_isaac" S2S_ISAAC_MODE=sync
 cd "$ISAAC_A0509_ROOT"; source common.sh
 "$ISAAC_SIM_ROOT/python.sh" "$PACKAGE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$ROOT/sync_isaac/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$ROOT")_sync" --steps 1
 ); }
run_phase sync_isaac isaac_sync
if [[ -s "$ROOT/sync_isaac/isaac_frames.json" && -s "$ROOT/sync_isaac/isaac_history.json" ]]; then run_phase sync_isaac_eval conda_py "$PACKAGE/sync_eval.py" "$ROOT"; fi
# Instrumented render path: source-hash guards and backup of all modified files. Do not overwrite the verified render_optics_88126 binary.
cp -p "$ORIGINAL_RENDER" "$ROOT/render.original.tmp"; mv "$ROOT/render.original.tmp" "$ROOT/render.original"
cp -p "$LIB" "$ROOT/lib.original.tmp"; mv "$ROOT/lib.original.tmp" "$ROOT/lib.original"
run_phase profile_patch python3 "$PACKAGE/profile_patch.py"
if phase_ok profile_patch; then run_phase optics_patch python3 "$PACKAGE/patch.py"; fi
if phase_ok profile_patch && phase_ok optics_patch; then
 run_phase build_profile cmake --build "$BUILD" --target render -j4
 if phase_ok build_profile; then
  export RENDER="$ORIGINAL_RENDER"; sha256sum "$RENDER" "$LIB" > "$ROOT/profile_binary.sha256"
  date -Is > "$ROOT/profile_monitor_start.txt"
  if command -v nvidia-smi >/dev/null; then
   nvidia-smi -q > "$ROOT/gpu_before.log" 2>&1 || true
   nvidia-smi --query-gpu=timestamp,index,utilization.gpu,utilization.memory,memory.used,memory.total,temperature.gpu,pstate,power.draw,clocks.sm,clocks.mem --format=csv -lms 200 > "$ROOT/gpu_telemetry.csv" 2> "$ROOT/gpu_telemetry.err" & MON_PID=$!
  else echo 'nvidia-smi not found' > "$ROOT/gpu_telemetry.err"; fi
  if command -v vmstat >/dev/null; then vmstat -t 1 > "$ROOT/vmstat.log" 2>&1 & SYS_PID=$!; fi
  mkdir -p "$ROOT/live"
  run_phase live env OUT="$ROOT/live" MODEL="$ROOT/tint.xml" S2S_LIVE_FRAMES=600 "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/live.py"
  stop_monitor
  if command -v nvidia-smi >/dev/null; then nvidia-smi -q > "$ROOT/gpu_after.log" 2>&1 || true; fi
  date -Is > "$ROOT/profile_monitor_end.txt"
 fi
fi
# Final trap records diagnostic completion separately from physics readiness and restores hashes.
