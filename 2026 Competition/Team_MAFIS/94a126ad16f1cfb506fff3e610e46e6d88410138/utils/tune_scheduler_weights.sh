#!/usr/bin/env bash
# Sweep w_cong and w_delay in scheduler_params.json on small maps to find
# weight values that maximize throughput. Overrides default via a temporary
# config file pointed at by LORR_SCHEDULER_CONFIG env var.

set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
BIN="${ROOT}/build/lifelong"
OUT_DIR="/tmp/lorr-tune-weights/$(date +%s)"
mkdir -p "$OUT_DIR"

# Test cell: (instance, pDelay)
TESTS=(
  "example_problems/maze.domain/maze-example_40.json:0.01"
  "example_problems/room.domain/room-example_150.json:0.001"
  "example_problems/random.domain/random-example_400.json:0.005"
)

# Grid: w_cong × w_delay
W_CONGS=(0.5 1.0 2.0 3.0)
W_DELAYS=(0.0 0.5 1.0)

printf "%-40s" "test"
for wc in "${W_CONGS[@]}"; do for wd in "${W_DELAYS[@]}"; do printf " wc=%.1f,wd=%.1f" "$wc" "$wd"; done; done
echo

for test in "${TESTS[@]}"; do
  inst="${test%:*}"
  pd="${test#*:}"
  base="$(basename "$inst" .json)@p=$pd"
  printf "%-40s" "$base"

  # Inject pDelay into instance
  instdir="$(dirname "$ROOT/$inst")"
  tmpj="${instdir}/_wtune_$(basename $inst .json).json"
  jq ".delayConfig.pDelay = $pd" "$ROOT/$inst" > "$tmpj"

  for wc in "${W_CONGS[@]}"; do
    for wd in "${W_DELAYS[@]}"; do
      # Generate temp scheduler config overriding w_cong + w_delay
      cfg="$OUT_DIR/sched_wc${wc}_wd${wd}.json"
      cat > "$cfg" <<EOF
{
  "default": {
    "solver": "greedy_lns",
    "k_prune": 30,
    "destroy_frac": 0.07,
    "max_lns_iters": 200,
    "w_len": 1.0,
    "w_delay": ${wd},
    "w_cong": ${wc},
    "w_idle": 0.1,
    "w_balance": 0.5,
    "expected_delay_duration": 20.0
  }
}
EOF
      outj="$OUT_DIR/$(basename $inst .json)_p${pd}_wc${wc}_wd${wd}.json"
      cd "$ROOT"
      LORR_SCHEDULER_CONFIG="$cfg" "$BIN" --inputFile "$tmpj" -o "$outj" -p 5000 -t 1000 -a 100 -s 500 -c 3 >/dev/null 2>&1 || true
      tasks=$(grep -o '"numTaskFinished":[0-9]*' "$outj" 2>/dev/null | head -1 | cut -d: -f2 || echo 0)
      printf " %13s" "$tasks"
    done
  done
  rm -f "$tmpj"
  echo
done
echo "Output: $OUT_DIR"
