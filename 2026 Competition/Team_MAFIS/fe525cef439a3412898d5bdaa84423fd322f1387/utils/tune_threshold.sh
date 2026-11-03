#!/usr/bin/env bash
# Sweep LORR_OVERRIDE_THRESHOLD values × 3 maps × delay points to find
# optimal executor override threshold.

set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${ROOT}/build/lifelong"
OUT_DIR="/tmp/lorr-tune/$(date +%s)"
mkdir -p "$OUT_DIR"

THRESHOLDS=(0.001 0.003 0.005 0.01 0.02)
TESTS=(
  "example_problems/maze.domain/maze-example_40.json:0.05"
  "example_problems/maze.domain/maze-example_40.json:0.01"
  "example_problems/room.domain/room-example_150.json:0.01"
  "example_problems/random.domain/random-example_400.json:0.05"
)

printf "%-40s" "test"
for t in "${THRESHOLDS[@]}"; do printf " thr=%-6s" "$t"; done
echo

for test in "${TESTS[@]}"; do
  inst="${test%:*}"
  pd="${test#*:}"
  base="$(basename "$inst" .json)@p=$pd"
  printf "%-40s" "$base"
  instdir="$(dirname "$ROOT/$inst")"
  tmpj="${instdir}/_tune_$(basename $inst .json).json"
  jq ".delayConfig.pDelay = $pd" "$ROOT/$inst" > "$tmpj"
  for thr in "${THRESHOLDS[@]}"; do
    outj="$OUT_DIR/$(basename $inst .json)_p${pd}_thr${thr}.json"
    cd "$ROOT"
    LORR_OVERRIDE_THRESHOLD="$thr" "$BIN" --inputFile "$tmpj" -o "$outj" -p 5000 -t 1000 -a 100 -s 500 -c 3 >/dev/null 2>&1 || true
    tasks=$(grep -o '"numTaskFinished":[0-9]*' "$outj" 2>/dev/null | head -1 | cut -d: -f2 || echo 0)
    printf " %10s" "$tasks"
  done
  rm -f "$tmpj"
  echo
done
echo "Output: $OUT_DIR"
