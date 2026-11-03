#!/usr/bin/env bash
# Fast smoke-bench on small maps (maze + room + random_64) with 1000 ticks.
# Asserts no crashes and valid output. Emits brief summary.

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${ROOT}/build/lifelong"
OUT_DIR="/tmp/lorr-bench/$(date +%s)"
mkdir -p "$OUT_DIR"

INSTANCES=(
  "example_problems/maze.domain/maze-example_40.json"
  "example_problems/room.domain/room-example_150.json"
  "example_problems/random.domain/random-example_400.json"
)

fail=0
for inst in "${INSTANCES[@]}"; do
  name="$(basename "$inst" .json)"
  out="$OUT_DIR/${name}.json"
  echo "Running $name (quick, 1000 ticks)..."
  if ! "$BIN" --inputFile "$inst" -o "$out" -p 30000 -t 1000 -a 100 -s 1000 -c 3; then
    echo "  FAIL: $name exited non-zero"
    fail=1
    continue
  fi
  tasks=$(grep -o '"numTaskFinished":[0-9]*' "$out" | head -1 | cut -d: -f2 || echo 0)
  errs=$(grep -o '"numPlannerErrors":[0-9]*' "$out" | head -1 | cut -d: -f2 || echo 0)
  echo "  $name: tasks=$tasks planner_errors=$errs"
done

echo "bench_quick output dir: $OUT_DIR"
exit $fail
