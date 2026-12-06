#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"; export OUT="$WORK_DIR/reports/alignment/filament_persistent_$id"
export SOURCE="$WORK_DIR/reports/alignment/robot_material_v2_20261204_174012_36857/candidate.xml"
export PREVIOUS="$WORK_DIR/reports/alignment/filament_sensor_20261204_174443_37099"
BUILDROOT="$WORK_DIR/tools/filament_persistent_$id"; mkdir -p "$OUT" "$BUILDROOT"
finish(){ rc=$?; echo "$rc" > "$OUT/exit_code.txt"; sha256sum -c "$OUT/source_before.sha256" > "$OUT/source_after.log" 2>&1 || true; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; }; trap finish EXIT
sha256sum "$SOURCE" > "$OUT/source_before.sha256"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/prepare.py" 2>&1 | tee "$OUT/prepare.log"
{ cmake --version; c++ --version; git --version; df -h "$BUILDROOT"; } > "$OUT/build_environment.txt" 2>&1
# Official version-pinned source; no sudo or changes to existing Python env.
git clone --depth 1 --branch 3.15.0 https://github.com/google-deepmind/mujoco.git "$BUILDROOT/source" > "$OUT/clone.log" 2>&1
git -C "$BUILDROOT/source" rev-parse HEAD > "$OUT/source_commit.txt"
python3 "$HERE/patch_render.py" "$BUILDROOT/source/sample/render.cc"
git -C "$BUILDROOT/source" diff > "$OUT/render.patch"
cmake -S "$BUILDROOT/source" -B "$BUILDROOT/build" -DCMAKE_BUILD_TYPE=Release -DMUJOCO_USE_FILAMENT=ON -DMUJOCO_BUILD_EXAMPLES=ON -DMUJOCO_BUILD_TESTS=OFF -DMUJOCO_BUILD_SIMULATE=OFF -DMUJOCO_TEST_PYTHON_UTIL=OFF > "$OUT/cmake.log" 2>&1
cmake --build "$BUILDROOT/build" --target render --parallel 4 > "$OUT/build.log" 2>&1
export PERSIST_RENDER="$(find "$BUILDROOT/build" -type f -name render -executable -print -quit)"; test -x "$PERSIST_RENDER"; test -d "$(dirname "$PERSIST_RENDER")/assets"
printf '%s\n' "$PERSIST_RENDER" > "$OUT/binary_path.txt"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/bench.py" 2>&1 | tee "$OUT/benchmark.log"
