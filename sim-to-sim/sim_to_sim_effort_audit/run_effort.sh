#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/effort_audit_$id"
export CANDIDATE="$WORK_DIR/reports/alignment/source_aligned_20261204_143831_23576/source_aligned.xml"
export RESPONSE_DIR="$OUT/reference"
mkdir -p "$RESPONSE_DIR"
a=0
(
 cd "$ISAAC_A0509_ROOT"; source common.sh
 "$ISAAC_SIM_ROOT/python.sh" "$HERE/isaac_grasp.py" "${base_args[@]}" --headless --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/effort_audit_$id" --steps 1
) >"$RESPONSE_DIR/isaac.log" 2>&1 || a=$?
if [[ "$a" == 0 ]] && { [[ ! -s "$RESPONSE_DIR/isaac_grasp.json" ]] || grep -q A0509_CONTROL_FATAL_EXCEPTION "$RESPONSE_DIR/isaac.log"; }; then a=98; fi
printf 'isaac %s\n' "$a" > "$OUT/status.txt"
b=0
if [[ "$a" == 0 ]]; then
 export REFERENCE="$RESPONSE_DIR/isaac_grasp.json" TARGET=Cube_7cm
 for mode in hold linear; do
  export MODE="$mode" RESPONSE_DIR="$OUT/$mode"; mkdir -p "$RESPONSE_DIR"
  rc=0; "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/replay.py" >"$RESPONSE_DIR/run.log" 2>&1 || rc=$?
  echo "$mode $rc" >> "$OUT/status.txt"; if [[ "$rc" != 0 ]]; then b=$rc; fi
 done
fi
tar -czf "$OUT.tar.gz" -C "$OUT" .
echo "UPLOAD: $OUT.tar.gz"
[[ "$a" == 0 && "$b" == 0 ]]
