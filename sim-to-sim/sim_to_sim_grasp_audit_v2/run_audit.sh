#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
export RESPONSE_DIR="$WORK_DIR/reports/alignment/grasp_audit_v2_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$RESPONSE_DIR"
set +e
( unset PYTHONPATH CONDA_PREFIX; cd "$ISAAC_SIM_ROOT"; ./python.sh "$HERE/usd_contact.py" ) >"$RESPONSE_DIR/usd.log" 2>&1
a=$?
set -e
if [[ $a == 0 ]]; then
  python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); assert d["rows"]' "$RESPONSE_DIR/usd_contact.json" >>"$RESPONSE_DIR/usd.log" 2>&1 || a=1
fi
printf 'USD exit: %s\n' "$a" | tee "$RESPONSE_DIR/status.txt"
tar -czf "$RESPONSE_DIR.tar.gz" -C "$RESPONSE_DIR" .
echo "UPLOAD: $RESPONSE_DIR.tar.gz"
exit "$a"
