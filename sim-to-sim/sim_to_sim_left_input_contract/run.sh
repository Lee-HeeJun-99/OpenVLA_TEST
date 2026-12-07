#!/usr/bin/env bash
set -eo pipefail
export PACKAGE="$(cd "$(dirname "$0")" && pwd)"
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export BUILD="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/build" SOURCE="$WORK_DIR/tools/filament_persistent_v2_20261204_182714_51055/source"
export OUT="$WORK_DIR/reports/alignment/left_input_contract_$(date +%Y%m%d_%H%M%S)_$$" ZERO_DELAY_MODE=experience S2S_ISAAC_MODE=fixed
export RESPONSE_DIR="$OUT"
FIXED="${1:-$WORK_DIR/reports/alignment/static_depth_v2_20261206_154208_142289.tar.gz}"
TIMING="${2:-$WORK_DIR/reports/alignment/prephysics_followup_20261206_141231_132248.tar.gz}"
DIRECT="${3:-$WORK_DIR/reports/alignment/left_direct_audit_20261206_222524_197840.tar.gz}"
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; set +e; if [[ -s "$OUT/before.sha256" ]]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz.tmp" -C "$OUT" . && gzip -t "$OUT.tar.gz.tmp" && mv "$OUT.tar.gz.tmp" "$OUT.tar.gz" || exit 94; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
exec 9>"$BUILD/.s2s_factorial.lock"; flock -n 9
printf '%s  %s\n' c224b3da066b0c859df45567f9ab63a83a6901066c8a49175a6c667b2f58bc17 "$ISAAC_A0509_ROOT/app/a0509_control_app.py" 411457fc584981f826c8dd1865ff282d1ac495254b6a9f1183fb3f87e1197ff9 "$ISAAC_A0509_ROOT/assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda" d309d7855bc36b84ca779278b9eb5860bdbb576fa9741c6f5b682a348f09a54e "$BUILD/bin/render_optics_88126" bd95473b6652932c7fa3d1cee8dfbf05dcf2be57b7cbeb11d00b7e994176d88b "$BUILD/lib/libmujoco.so.3.15.0" > "$OUT/before.sha256"
sha256sum -c "$OUT/before.sha256"
python3 "$PACKAGE/prepare.py" "$OUT" "$FIXED" "$TIMING" "$DIRECT" | tee "$OUT/prepare.log"
python3 "$PACKAGE/source_scan.py" | tee "$OUT/source_scan.log"
( cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$PACKAGE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$OUT/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$OUT")" --steps 1 ) 2>&1 | tee "$OUT/isaac_capture.log"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/compare.py" 2>&1 | tee "$OUT/compare.log"
