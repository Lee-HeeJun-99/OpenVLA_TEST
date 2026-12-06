#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export RESPONSE_DIR="$WORK_DIR/reports/alignment/runtime_contact_$id"
mkdir -p "$RESPONSE_DIR"
set +e
(
 cd "$ISAAC_A0509_ROOT"
 source common.sh
 "$ISAAC_SIM_ROOT/python.sh" "$HERE/probe.py" "${base_args[@]}" --headless --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/runtime_contact_$id" --steps 1
) >"$RESPONSE_DIR/isaac.log" 2>&1
a=$?
if [[ "$a" == 0 ]] && { [[ ! -s "$RESPONSE_DIR/runtime_contact.json" ]] || grep -q A0509_CONTROL_FATAL_EXCEPTION "$RESPONSE_DIR/isaac.log"; }; then a=98; fi
printf 'Isaac exit: %s\n' "$a" | tee "$RESPONSE_DIR/status.txt"
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .
echo "UPLOAD: $RESPONSE_DIR.tar.gz"
exit "$a"
