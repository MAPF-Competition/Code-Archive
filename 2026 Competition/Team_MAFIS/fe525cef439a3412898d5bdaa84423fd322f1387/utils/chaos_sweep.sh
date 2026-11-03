#!/usr/bin/env bash
# Sweep pDelay on maze + room + random_64 to measure executor robustness.
# Outputs table of tasks_finished per (map, pDelay).

set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${ROOT}/build/lifelong"
OUT_DIR="/tmp/lorr-chaos/$(date +%s)"
mkdir -p "$OUT_DIR"

INSTANCES=(
  "example_problems/maze.domain/maze-example_40.json"
  "example_problems/room.domain/room-example_150.json"
  "example_problems/random.domain/random-example_400.json"
)
PDELAYS=(0.0 0.001 0.005 0.01 0.05)

printf "%-30s " "instance"
for pd in "${PDELAYS[@]}"; do printf "%8s " "p=$pd"; done
echo

for inst in "${INSTANCES[@]}"; do
  base="$(basename "$inst" .json)"
  instdir="$(dirname "$ROOT/$inst")"
  printf "%-30s " "$base"
  for pd in "${PDELAYS[@]}"; do
    # Place chaos JSON IN THE INSTANCE DIR so relative paths resolve.
    tmpj="${instdir}/_chaos_${base}_p${pd}.json"
    outj="$OUT_DIR/${base}_p${pd}_result.json"
    jq ".delayConfig.pDelay = $pd" "$ROOT/$inst" > "$tmpj"
    cd "$ROOT"
    "$BIN" --inputFile "$tmpj" -o "$outj" -p 5000 -t 1000 -a 100 -s 500 -c 3 >/dev/null 2>&1 || true
    tasks=$(grep -o '"numTaskFinished":[0-9]*' "$outj" 2>/dev/null | head -1 | cut -d: -f2 || echo 0)
    printf "%8s " "$tasks"
    rm -f "$tmpj"
  done
  echo
done
echo "Output: $OUT_DIR"
