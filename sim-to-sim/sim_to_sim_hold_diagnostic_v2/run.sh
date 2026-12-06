#!/usr/bin/env bash
set -Eeuo pipefail
ROOT="${S2S_ROOT:-$HOME/a0509_vla_linux_field_bundle_20260903/lhj/sim-to-sim}"
HERE=$(cd "$(dirname "$0")" && pwd)
BUILD="$ROOT/tools/filament_persistent_v2_20261204_182714_51055/build"
SOURCE="$ROOT/tools/filament_persistent_v2_20261204_182714_51055/source"
MODEL="$ROOT/reports/alignment/prephysics_followup_20261206_141231_132248/tint.xml"
LIB="$BUILD/lib/libmujoco.so.3.15.0"
OUT="$ROOT/reports/alignment/hold_diagnostic_v2_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$OUT"
finish(){ rc=$?; trap - EXIT; echo "$rc" > "$OUT/exit_code.txt"; tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "RESULT: $OUT.tar.gz (exit=$rc)"; exit "$rc"; }
trap finish EXIT
for f in "$MODEL" "$LIB" "$SOURCE/include/mujoco/mujoco.h"; do [[ -f "$f" ]] || { echo "Missing: $f"; exit 2; }; done
sha256sum "$MODEL" "$LIB" > "$OUT/before.sha256"
CXX=${CXX:-$(command -v clang++-18 || command -v g++)}
flags=(); if [[ "$CXX" == *clang* && -d /usr/lib/gcc/x86_64-linux-gnu/11 ]]; then flags+=(--gcc-install-dir=/usr/lib/gcc/x86_64-linux-gnu/11); fi
"$CXX" "${flags[@]}" -std=c++20 -O2 -I"$SOURCE/include" "$HERE/diagnostic.cc" "$LIB" -Wl,-rpath,"$BUILD/lib" -o "$OUT/diagnostic" > "$OUT/build.log" 2>&1 || { cat "$OUT/build.log"; exit 3; }
LD_LIBRARY_PATH="$BUILD/lib:${LD_LIBRARY_PATH:-}" "$OUT/diagnostic" "$MODEL" "$OUT" 2>&1 | tee "$OUT/run.log"
sha256sum -c "$OUT/before.sha256" | tee "$OUT/integrity.log"
