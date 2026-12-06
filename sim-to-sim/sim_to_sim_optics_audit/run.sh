#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_optics_audit"
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build"
export SOURCE="${BUILD%/build}/source"
export MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
export ISAAC_INFO="$WORK_DIR/reports/alignment/lighting_20261204_171309_34105/isaac_lighting.json"
export REFERENCE="$BUILD/bin/render_factorial_85898"
export ORIGINAL="$BUILD/bin/render"
export OUT="$WORK_DIR/reports/alignment/optics_audit_$(date +%Y%m%d_%H%M%S)_$$"
export CANDIDATE="$BUILD/bin/render_optics_${OUT##*_}"
mkdir -p "$OUT"
exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9 || exit 1
finish(){ rc=$?; trap - EXIT; set +e
 if [ -d "$OUT/source_backup" ]; then cp -a "$OUT/source_backup/." "$SOURCE/" || rc=91; fi
 if [ -f "$OUT/render.original" ]; then cp -p "$OUT/render.original" "$ORIGINAL" && rm "$OUT/render.original" || rc=92; fi
 if [ -f "$OUT/before.sha256" ]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi
 echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
sha256sum "$MODEL" "$REFERENCE" "$ORIGINAL" "$BUILD/lib/libmujoco.so.3.15.0" "$SOURCE/src/render/filament/core/scene_view.cc" "$SOURCE/src/render/filament/support/model_objects.cc" > "$OUT/before.sha256"
printf '%s  %s\n' 694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8 "$MODEL" 82b4322fe4a300666ad170ffb4b11df7b4c0e7bfb6bd2afa90a91ea78ab5875d "$REFERENCE" | sha256sum -c
cp -p "$ORIGINAL" "$OUT/render.original"
cp "$ISAAC_INFO" "$OUT/isaac_lighting.json"
python3 "$HERE/evidence.py"
python3 "$HERE/patch.py"
cmake --build "$BUILD" --target render -j4 2>&1 | tee "$OUT/build.log"
cp -p "$ORIGINAL" "$CANDIDATE"; cp -p "$OUT/render.original" "$ORIGINAL"
sha256sum "$CANDIDATE" > "$OUT/candidate.sha256"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/audit.py" 2>&1 | tee "$OUT/run.log"
