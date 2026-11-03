#!/usr/bin/env bash
# Runs the v3.1.0 default planner + default scheduler + default executor on all
# 7 evaluation instances. Outputs per-instance metrics to
# benchmarks/baselines/v3.1.0_default.json.

set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${ROOT}/build/lifelong"
OUT="${ROOT}/benchmarks/baselines/v3.1.0_default.json"
TMP="$(mktemp -d)"

INSTANCES=(
  "example_problems/maze.domain/maze-example_40.json"
  "example_problems/room.domain/room-example_150.json"
  "example_problems/random.domain/random-example_400.json"
  "example_problems/city.domain/bos-example_600.json"
  "example_problems/warehouse.domain/fulfill-example_2500.json"
  "example_problems/game.domain/orz-example_1800.json"
  "example_problems/iron_harvest.domain/iron-example_10000.json"
)

if [[ ! -x "$BIN" ]]; then
  echo "ERROR: build/lifelong missing. Run ./compile.sh first." >&2
  exit 1
fi

echo "{" > "$OUT"
echo "  \"timestamp\": \"$(date -u +%FT%TZ)\"," >> "$OUT"
echo "  \"start_kit_version\": \"$(cat "${ROOT}/version.txt")\"," >> "$OUT"
echo "  \"instances\": {" >> "$OUT"

FIRST=1
for inst in "${INSTANCES[@]}"; do
  name="$(basename "$inst" .json)"
  out_file="$TMP/${name}.json"
  echo "Running $name..."
  cd "$ROOT"
  "$BIN" --inputFile "$inst" -o "$out_file" -p 30000 -t 1000 -a 100 -s 5000 -c 3 || echo "  (exit $?)"
  tasks=$(grep -o '"numTaskFinished":[0-9]*' "$out_file" | head -1 | cut -d: -f2 || echo 0)
  errors=$(grep -o '"numPlannerErrors":[0-9]*' "$out_file" | head -1 | cut -d: -f2 || echo 0)
  sched_errs=$(grep -o '"numScheduleErrors":[0-9]*' "$out_file" | head -1 | cut -d: -f2 || echo 0)
  timeouts=$(grep -o '"numEntryTimeouts":[0-9]*' "$out_file" | head -1 | cut -d: -f2 || echo 0)
  [[ $FIRST -eq 1 ]] && FIRST=0 || echo "," >> "$OUT"
  echo -n "    \"$name\": { \"tasks\": ${tasks}, \"planner_errs\": ${errors}, \"sched_errs\": ${sched_errs}, \"timeouts\": ${timeouts} }" >> "$OUT"
done

echo "" >> "$OUT"
echo "  }" >> "$OUT"
echo "}" >> "$OUT"
echo "Baseline saved to $OUT"
