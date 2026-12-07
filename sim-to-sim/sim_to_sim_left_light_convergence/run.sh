#!/usr/bin/env bash
set -eo pipefail
export PACKAGE="$(cd "$(dirname "$0")" && pwd)"
cd ~/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim
source configs/env.sh
export OUT="$WORK_DIR/reports/alignment/left_light_convergence_$(date +%Y%m%d_%H%M%S)_$$" RESPONSE_DIR="$WORK_DIR/reports/alignment/unused"
export RESPONSE_DIR="$OUT" ZERO_DELAY_MODE=experience S2S_ISAAC_MODE=fixed
ARCHIVE="${1:-$WORK_DIR/reports/alignment/left_paired_light_20261206_213916_195024.tar.gz}"
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; set +e; if [[ -s "$OUT/before.sha256" ]]; then sha256sum -c "$OUT/before.sha256" > "$OUT/integrity.log" 2>&1 || rc=93; fi; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz.tmp" -C "$OUT" . && gzip -t "$OUT.tar.gz.tmp" && mv "$OUT.tar.gz.tmp" "$OUT.tar.gz" || exit 94; echo "UPLOAD: $OUT.tar.gz"; exit "$rc"; }
trap finish EXIT; trap 'exit 130' INT; trap 'exit 143' TERM
printf '%s  %s\n' edc41a567a5eeee3a91e1974df37478bc223aab491218e7740db3ffcb5135905 "$ARCHIVE" > "$OUT/input.sha256"; sha256sum -c "$OUT/input.sha256"
sha256sum "$ISAAC_A0509_ROOT/app/a0509_control_app.py" "$ISAAC_A0509_ROOT/assets/a0509_urdf/USD/version_1/a0509_version_1_scaled_85x60.usda" > "$OUT/before.sha256"
python3 "$PACKAGE/prepare.py" "$ARCHIVE"
( cd "$ISAAC_A0509_ROOT"; source common.sh; "$ISAAC_SIM_ROOT/python.sh" "$PACKAGE/probe.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$OUT/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/$(basename "$OUT")" --steps 1 ) 2>&1 | tee "$OUT/isaac_capture.log"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$PACKAGE/compare.py" | tee "$OUT/compare.log"
