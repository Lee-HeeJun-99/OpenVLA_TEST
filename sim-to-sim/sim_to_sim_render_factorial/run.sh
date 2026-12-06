#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_render_factorial"
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build"
export SOURCE="${BUILD%/build}/source"
export AUDIT_BASE="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541"
export AUDIT_OLD="$WORK_DIR/reports/alignment/filament_sensor_20261204_174443_37099"
export AUDIT_BIN="$BUILD/bin/render"
export OUT="$WORK_DIR/reports/alignment/render_factorial_$(date +%Y%m%d_%H%M%S)_$$"
export CANDIDATE="$BUILD/bin/render_factorial_${OUT##*_}"
mkdir -p "$OUT"
# Keep the same binary directory for relative assets and RPATH.
exec 9>"$BUILD/.s2s_factorial.lock"
flock -n 9 || { echo 'Another factorial build is running'; exit 1; }
finish(){ rc=$?; trap - EXIT; set +e
 if [ -d "$OUT/source_backup" ]; then cp -a "$OUT/source_backup/." "$SOURCE/" || rc=91; fi
 if [ -f "$OUT/render.original" ]; then cp -p "$OUT/render.original" "$AUDIT_BIN" || rc=92; rm -f "$OUT/render.original"; fi
 sha256sum -c "$OUT/before.sha256" > "$OUT/hash_check.log" 2>&1 || rc=93
 echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
sha256sum "$AUDIT_BIN" "$AUDIT_BASE/benchmark.xml" "$AUDIT_BASE/environment_candidate.xml" "$AUDIT_OLD/frames.json" "$SOURCE/src/render/filament/core/scene_view.cc" "$SOURCE/src/render/filament/support/model_objects.cc" "$BUILD/lib/libmujoco.so.3.15.0" > "$OUT/before.sha256"
cp -p "$AUDIT_BIN" "$OUT/render.original"
cp "$BUILD/CMakeCache.txt" "$OUT/CMakeCache.txt"
python3 "$HERE/patch.py"
cmake --build "$BUILD" --target render -j4 2>&1 | tee "$OUT/build.log"
cp -p "$AUDIT_BIN" "$CANDIDATE"
cp -p "$OUT/render.original" "$AUDIT_BIN"
sha256sum "$CANDIDATE" > "$OUT/candidate.sha256"
ldd "$CANDIDATE" > "$OUT/ldd.txt"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/audit.py" 2>&1 | tee "$OUT/run.log"
