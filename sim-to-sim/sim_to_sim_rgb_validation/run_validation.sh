#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE/.."
source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
OUT="$WORK_DIR/reports/alignment/rgb_validation_$id"
IMAGES="$DATA_DIR/raw/paired/rgb_validation_$id"
mkdir -p "$OUT" "$IMAGES"
for target in yellow blue; do
 export VALIDATION_TARGET="$target" RESPONSE_DIR="$OUT/$target/reference" PAIR_IMAGES="$IMAGES/$target/reference"
 mkdir -p "$RESPONSE_DIR" "$PAIR_IMAGES"
 a=0
 (
 cd "$ISAAC_A0509_ROOT"
 source common.sh
 "$ISAAC_SIM_ROOT/python.sh" "$HERE/isaac_grasp.py" "${base_args[@]}" --headless --enable-camera --smoke-test --smoke-report "$RESPONSE_DIR/isaac_smoke.json" --output-root "$DATA_DIR/raw/isaac_sim/rgb_validation_${id}_${target}" --steps 1
 ) >"$RESPONSE_DIR/isaac.log" 2>&1 || a=$?
 if [[ "$a" == 0 ]] && { [[ ! -s "$RESPONSE_DIR/isaac_grasp.json" ]] || grep -q A0509_CONTROL_FATAL_EXCEPTION "$RESPONSE_DIR/isaac.log"; }; then a=98; fi
 echo "$target isaac $a" | tee -a "$OUT/status.txt"
 for v in baseline combined; do
  export RESPONSE_DIR="$OUT/$target/$v" PAIR_IMAGES="$IMAGES/$target/$v" CANDIDATE="$HERE/$v.xml"
  mkdir -p "$RESPONSE_DIR" "$PAIR_IMAGES"
  b=99
  if [[ -s "$OUT/$target/reference/snapshots.json" ]]; then
   cp "$OUT/$target/reference/snapshots.json" "$RESPONSE_DIR/"
   ln -s "$IMAGES/$target/reference/isaac" "$PAIR_IMAGES/isaac"
   b=0
   MUJOCO_GL=egl "$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/replay.py" >"$RESPONSE_DIR/run.log" 2>&1 || b=$?
   if [[ "$b" == 0 && ! -s "$RESPONSE_DIR/replay.json" ]]; then b=98; fi
  fi
  echo "$target $v $b" | tee -a "$OUT/status.txt"
 done
done
python3 "$HERE/summarize.py" "$OUT"
tar -czf "$OUT.tar.gz" -C "$OUT" . -C "$IMAGES" .
echo "UPLOAD: $OUT.tar.gz"
