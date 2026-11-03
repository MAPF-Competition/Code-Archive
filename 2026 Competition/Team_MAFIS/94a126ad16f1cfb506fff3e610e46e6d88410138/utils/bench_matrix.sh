#!/usr/bin/env bash
# Multi-instance bench across variants/ dir. Emits summary CSV.
# Usage: bench_matrix.sh [ticks]  (default 2000)

set -uo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${ROOT}/build/lifelong"
TICKS="${1:-2000}"
STAMP=$(date +%Y%m%d_%H%M%S)
OUT_DIR="/tmp/lorr-bench/matrix_${STAMP}"
mkdir -p "$OUT_DIR"

INSTANCES=(
  "example_problems/variants/maze-A_clone.json"
  "example_problems/variants/maze-B_like.json"
  "example_problems/variants/room-A_like.json"
  "example_problems/variants/room-B_like.json"
  "example_problems/variants/rand_dense.json"
)
# Heavy variants (infeasible on M4 within reasonable time). Run via
# LORR_BENCH_HEAVY=1 to include:
if [ "${LORR_BENCH_HEAVY:-0}" = "1" ]; then
  INSTANCES+=(
    "example_problems/variants/bos_like.json"
    "example_problems/variants/fulfill-A_like.json"
    "example_problems/variants/fulfill-B_like.json"
    "example_problems/variants/fulfill-C_like.json"
  )
fi

CSV="${OUT_DIR}/summary.csv"
echo "instance,tasks,sched_errors,planner_errors,wall_seconds" > "$CSV"

for inst in "${INSTANCES[@]}"; do
  name="$(basename "$inst" .json)"
  out="$OUT_DIR/${name}.json"
  start=$(date +%s)
  echo ">>> $name (ticks=$TICKS)..."
  "$BIN" -i "$inst" -o "$out" -p 30000 -t 1000 -a 100 -s "$TICKS" -c 3 >/dev/null 2>&1
  rc=$?
  end=$(date +%s)
  wall=$((end - start))
  if [ $rc -ne 0 ] || [ ! -f "$out" ]; then
    echo "  FAIL rc=$rc"
    echo "${name},NA,NA,NA,${wall}" >> "$CSV"
    continue
  fi
  tasks=$(python3 -c "import json; print(json.load(open('$out')).get('numTaskFinished',0))")
  schedE=$(python3 -c "import json; print(len(json.load(open('$out')).get('scheduleErrors',[])))")
  planE=$(python3 -c "import json; print(json.load(open('$out')).get('numPlannerErrors',0))")
  echo "  tasks=$tasks schedE=$schedE planE=$planE wall=${wall}s"
  echo "${name},${tasks},${schedE},${planE},${wall}" >> "$CSV"
done

echo ""
echo "=== summary ==="
column -s, -t < "$CSV"
echo ""
echo "CSV: $CSV"
echo "Out: $OUT_DIR"
