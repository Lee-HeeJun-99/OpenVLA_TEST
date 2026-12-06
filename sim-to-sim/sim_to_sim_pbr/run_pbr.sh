#!/usr/bin/env bash
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; cd "$HERE/.."; source configs/env.sh
id="$(date +%Y%m%d_%H%M%S)_$$"
export OUT="$WORK_DIR/reports/alignment/pbr_$id" SOURCE="$WORK_DIR/reports/alignment/environment_uv_20261204_154441_27128/environment_uv_candidate.xml" SNAPSHOTS="$WORK_DIR/reports/alignment/kinematic_v3_20261204_131030_15762/snapshots.json"
mkdir -p "$OUT"; status="$OUT/status.txt"
finish(){ tar -czf "$OUT.tar.gz" -C "$OUT" .; echo "UPLOAD: $OUT.tar.gz"; }
trap finish EXIT
uname -a > "$OUT/system.txt"; nvidia-smi >> "$OUT/system.txt" 2>&1 || true
sha256sum "$SOURCE" > "$OUT/source_before.sha256"
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/prepare.py" > "$OUT/prepare.log" 2>&1 || { echo 'prepare BLOCKED' | tee -a "$status"; exit 1; }
echo 'prepare PASS' | tee -a "$status"
# Separate official release directory, never change conda packages or system libraries.
install="$WORK_DIR/tools/pbr_release_$id"; mkdir -p "$install"; cd "$install"
asset=mujoco-3.15.0-linux-x86_64.tar.gz
base=https://github.com/google-deepmind/mujoco/releases/download/3.15.0
for f in "$asset" "$asset.sha256"; do
 curl --fail --location --retry 2 --connect-timeout 20 --max-time 600 "$base/$f" -o "$f" >> "$OUT/download.log" 2>&1 || { echo 'download BLOCKED' | tee -a "$status"; exit 1; }
done
# Verify against publisher checksum before extracting.
expected=$(awk 'NR==1{print $1}' "$asset.sha256"); [[ "$expected" =~ ^[a-fA-F0-9]{64}$ ]] || { echo 'checksum format BLOCKED' | tee -a "$status"; exit 1; }
printf '%s  %s\n' "$expected" "$asset" | sha256sum -c - > "$OUT/checksum.log" 2>&1 || { echo 'checksum FAIL' | tee -a "$status"; exit 1; }
tar -xzf "$asset"; find "$install" -maxdepth 4 -type f > "$OUT/release_files.txt"
render=$(find "$install" -type f -path '*/bin/render' -print -quit)
if [[ -z "$render" || ! -x "$render" ]]; then echo 'release render executable BLOCKED' | tee -a "$status"; exit 1; fi
ldd "$render" > "$OUT/render_ldd.txt" 2>&1 || true
"$render" --help > "$OUT/render_help.txt" 2>&1 || true
sha256sum "$render" > "$OUT/render.sha256"
for backend in filament classic; do
 for case in baseline repeat intensity roughness metallic; do
  model="$case"; [[ "$case" == repeat ]] && model=baseline
  rc=0; timeout 180 "$render" "$OUT/$model.xml" "$OUT/${backend}_${case}.png" --backend="$backend" --camera=left_Camera --width=1280 --height=720 --key=pbr_diagnostic --steps=0 --geomgroup=111000 > "$OUT/${backend}_${case}.log" 2>&1 || rc=$?
  echo "$backend $case $rc" | tee -a "$status"
 done
done
"$CONDA_EXE" run --no-capture-output -n "$MUJOCO_ENV" python "$HERE/analyze.py" > "$OUT/analysis.log" 2>&1 || echo 'analysis BLOCKED' | tee -a "$status"
sha256sum -c "$OUT/source_before.sha256" > "$OUT/source_after.log" 2>&1 || echo 'source changed FAIL' | tee -a "$status"
