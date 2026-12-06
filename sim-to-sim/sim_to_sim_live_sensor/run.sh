#!/usr/bin/env bash
set -eo pipefail
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
HERE="$PWD/sim_to_sim_live_sensor"
export MODEL="$WORK_DIR/reports/alignment/filament_runtime_20261205_210045_3541/environment_candidate.xml"
export RENDER="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build/bin/render_factorial_85898"
export LIB="${RENDER%/bin/*}/lib/libmujoco.so.3.15.0"
export OUT="$WORK_DIR/reports/alignment/live_sensor_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; set +e; if [ -f "$OUT/before.sha256" ]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT
printf '%s  %s\n' 694bf6b425bf23b56d05820d85887a0108197851d813a75f7a6e536d18a7c0d8 "$MODEL" 82b4322fe4a300666ad170ffb4b11df7b4c0e7bfb6bd2afa90a91ea78ab5875d "$RENDER" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$LIB" > "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256"
ldd "$RENDER" > "$OUT/ldd.txt"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/live.py" 2>&1 | tee "$OUT/run.log"
