#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_a0509_optics"
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build" SOURCE="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/source"
export MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
export RENDER="$BUILD/bin/render" OUT="$WORK_DIR/reports/alignment/a0509_optics_$(date +%Y%m%d_%H%M%S)_$$"
ROOT="$OUT"; LIB="$BUILD/lib/libmujoco.so.3.15.0"; REFERENCE="$BUILD/bin/render_optics_88126"
mkdir -p "$ROOT"; exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
finish(){ rc=$?; trap - EXIT; set +e
 if [[ -d "$ROOT/source_backup" ]]; then cp -a "$ROOT/source_backup/." "$SOURCE/" || rc=91; fi
 if [[ -f "$ROOT/render.original" ]]; then cp -p "$ROOT/render.original" "$RENDER" && rm "$ROOT/render.original" || rc=92; fi
 if [[ -f "$ROOT/lib.original" ]]; then cp -p "$ROOT/lib.original" "$LIB" && rm "$ROOT/lib.original" || rc=92; fi
 if [[ -f "$ROOT/before.sha256" ]]; then sha256sum -c "$ROOT/before.sha256" > "$ROOT/integrity.log" 2>&1 || rc=93; fi
 echo "$rc" > "$ROOT/exit_code.txt"; tar -czf "$ROOT.tar.gz" -C "$ROOT" .; echo "UPLOAD: $ROOT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
sha256sum "$MODEL" "$REFERENCE" "$RENDER" "$LIB" "$SOURCE/sample/render.cc" "$SOURCE/src/render/filament/core/"{texture,render_target,scene_view}.cc "$SOURCE/src/render/filament/support/model_objects.cc" "$ISAAC_A0509_ROOT/app/a0509_control_app.py" "$ISAAC_A0509_ROOT/assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda" > "$ROOT/before.sha256"
printf '%s  %s\n' 694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8 "$MODEL" d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$REFERENCE" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$LIB" | sha256sum -c
export S2S_DITHER_OFF=1 S2S_UV_FALLBACK=1 S2S_CG_FIX=1 S2S_CAMERA_SOURCE_EXPOSURE=1 ZERO_DELAY_MODE=experience
unset S2S_PERSIST_DIR S2S_FLOAT_TARGET S2S_SHUTTER_SECONDS
# Independent fresh Isaac processes, no changes to original scene files.
for kind in key_ref dome_ref; do for rep in a b; do
 d="$ROOT/standard_${kind}_${rep}"; mkdir -p "$d"; rc=0
 OUT="$d" STANDARD_CASE="$kind" "$ISAAC_SIM_ROOT/python.sh" "$HERE/isaac.py" > "$d/isaac.log" 2>&1 || rc=$?
 echo "$rc" > "$d/exit_code.txt"
done; done
for rep in a b; do
 d="$ROOT/capture_$rep"; mkdir -p "$d"; rc=0
 (export OUT="$d" RESPONSE_DIR="$d"; cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$d/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$ROOT")_$rep" --steps 1) > "$d/isaac.log" 2>&1 || rc=$?
 echo "$rc" > "$d/exit_code.txt"
done
export OUT="$ROOT"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/candidates.py" | tee "$ROOT/candidates.log"
cp -p "$RENDER" "$ROOT/render.original"; cp -p "$LIB" "$ROOT/lib.original"
python3 "$HERE/patch.py"; python3 "$HERE/float_patch.py"
cmake --build "$BUILD" --target render -j4 2>&1 | tee "$ROOT/build.log"
sha256sum "$RENDER" "$LIB" > "$ROOT/diagnostic_binary.sha256"
rc=0; "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/pair.py" > "$ROOT/pair.log" 2>&1 || rc=$?; echo "$rc" > "$ROOT/pair_exit.txt"
for variant in baseline light; do
 d="$ROOT/live_$variant"; mkdir -p "$d"; rc=0
 OUT="$d" MODEL="$ROOT/$variant.xml" "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/live.py" > "$d/live.log" 2>&1 || rc=$?
 echo "$rc" > "$d/exit_code.txt"
done
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/check.py" | tee "$ROOT/check.log"
