#!/usr/bin/env bash
# Compare latest /tmp/lorr-bench/<TS>/ results to benchmarks/baselines/v3.1.0_default.json

set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BASE="${ROOT}/benchmarks/baselines/v3.1.0_default.json"
LATEST=$(ls -dt /tmp/lorr-bench/*/ 2>/dev/null | head -1)

if [[ -z "$LATEST" ]]; then echo "No bench results in /tmp/lorr-bench/"; exit 1; fi
if [[ ! -f "$BASE" ]]; then echo "No baseline at $BASE — run utils/baseline_v310.sh first"; exit 1; fi

echo "Baseline: $BASE"
echo "Latest:   $LATEST"
echo ""
echo "Instance | Baseline | Current | Delta"
echo "---------|----------|---------|------"
for f in "$LATEST"*.json; do
  name="$(basename "$f" .json)"
  cur=$(grep -o '"numTaskFinished":[0-9]*' "$f" | head -1 | cut -d: -f2 || echo 0)
  base=$(python3 -c "import json,sys; d=json.load(open('$BASE')); print(d['instances'].get('$name',{}).get('tasks','?'))" 2>/dev/null || echo '?')
  delta="?"
  if [[ "$base" != "?" && "$base" -gt 0 ]]; then
    delta="$(( (cur - base) * 100 / base ))%"
  fi
  printf "%-25s | %8s | %8s | %s\n" "$name" "$base" "$cur" "$delta"
done
