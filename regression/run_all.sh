#!/usr/bin/env bash
# Regression run over the real parts in data/real/. Usage: regression/run_all.sh [outdir] [jobs]
cd "$(dirname "$0")/.."
OUT=${1:-/tmp/stl2cad_reg}
JOBS=${2:-4}
mkdir -p "$OUT"

# part  units: every data/real/<part>/part.json with units
python - > "$OUT/parts.txt" <<'PY'
import glob, json
for f in sorted(glob.glob('data/real/*/part.json')):
    p = json.load(open(f))
    if p.get('units'):
        print(p['name'], p['units'])
PY

run_one() {
  stem=$1; u=$2; out=$3
  start=$(date +%s)
  timeout 900 python -m stl2cad.cli "data/real/$stem/${stem}_design.stl" --name "$stem" --units "$u" -o "$out/$stem" > "$out/$stem.log" 2>&1
  rc=$?
  echo "$stem rc=$rc t=$(( $(date +%s) - start ))s"
}
export -f run_one
xargs -P "$JOBS" -L 1 bash -c 'run_one "$0" "$1" '"$OUT" < "$OUT/parts.txt"
