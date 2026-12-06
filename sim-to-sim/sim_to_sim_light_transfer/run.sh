#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_light_transfer"
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build" SOURCE="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/source"
export OUT="$WORK_DIR/reports/alignment/light_transfer_$(date +%Y%m%d_%H%M%S)_$$"
export RENDER="$BUILD/bin/render"
MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
LIB="$BUILD/lib/libmujoco.so.3.15.0"; REFERENCE="$BUILD/bin/render_optics_88126"
mkdir -p "$OUT"; exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
finish(){ rc=$?; trap - EXIT; set +e
 if [[ -d "$OUT/source_backup" ]]; then cp -a "$OUT/source_backup/." "$SOURCE/" || rc=91; fi
 if [[ -f "$OUT/render.original" ]]; then cp -p "$OUT/render.original" "$RENDER" && rm "$OUT/render.original" || rc=92; fi
 if [[ -f "$OUT/lib.original" ]]; then cp -p "$OUT/lib.original" "$LIB" && rm "$OUT/lib.original" || rc=92; fi
 if [[ -f "$OUT/before.sha256" ]]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi
 echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
sha256sum "$MODEL" "$REFERENCE" "$RENDER" "$LIB" "$SOURCE/sample/render.cc" "$SOURCE/src/render/filament/core/"{texture,render_target,scene_view}.cc "$SOURCE/src/render/filament/support/model_objects.cc" > "$OUT/before.sha256"
printf '%s  %s\n' 694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8 "$MODEL" d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$REFERENCE" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$LIB" | sha256sum -c
python3 "$HERE/source_audit.py"
find "$ISAAC_SIM_ROOT" -type f \( -name '*.kit' -o -name '*.toml' -o -name '*.py' -o -name '*.json' \) -print0 | xargs -0 -r grep -inE 'usdluxVersion|PhotometricDistantLight|PhotometricDomeLight|defaultUsdLuxVersion' > "$OUT/rtx_light_config.txt" 2>/dev/null || true
"$ISAAC_SIM_ROOT/python.sh" "$HERE/isaac.py" > "$OUT/isaac.log" 2>&1
cp -p "$RENDER" "$OUT/render.original"; cp -p "$LIB" "$OUT/lib.original"
python3 "$HERE/patch.py"; python3 "$HERE/float_patch.py"
cmake --build "$BUILD" --target render -j4 2>&1 | tee "$OUT/build.log"
sha256sum "$RENDER" "$LIB" > "$OUT/diagnostic_binary.sha256"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/mj.py" 2>&1 | tee "$OUT/mj.log"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/check.py" | tee "$OUT/check.log"
