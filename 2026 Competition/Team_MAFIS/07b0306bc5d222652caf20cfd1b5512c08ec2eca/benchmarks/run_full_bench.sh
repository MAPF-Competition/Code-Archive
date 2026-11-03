#!/bin/bash
cd "$(dirname "$0")/.."
TICKS=${1:-1000}

INSTANCES=(
    "example_problems/random.domain/random_32_32_20_100.json"
    "example_problems/city.domain/paris_1_256_250.json"
    "example_problems/game.domain/brc202d_500.json"
    "example_problems/warehouse.domain/warehouse_small_200.json"
    "example_problems/warehouse.domain/sortation_large_2000.json"
)

mkdir -p benchmarks/results

run_config() {
    local cfg_name="$1"
    local cfg_json="$2"
    for inst in "${INSTANCES[@]}"; do
        local NAME=$(basename "$inst" .json)
        local OUT="benchmarks/results/${NAME}_${cfg_name}.json"
        echo "$cfg_json" > config.json
        echo -n "${cfg_name} | ${NAME}... "
        ./build/lifelong --inputFile "$inst" -o "$OUT" -s "$TICKS" -c 3 > /dev/null 2>&1
        local EC=$?
        if [ $EC -eq 0 ]; then
            local TASKS=$(python3 -c "import json; print(json.load(open('$OUT'))['numTaskFinished'])" 2>/dev/null)
            local ERRORS=$(python3 -c "import json; print(json.load(open('$OUT'))['numPlannerErrors'])" 2>/dev/null)
            echo "tasks=$TASKS err=$ERRORS"
        else
            echo "CRASH (exit $EC)"
        fi
    done
}

run_config "baseline" '{"algorithm":{"executor":"baseline","scheduler":"greedy","planner":"default"}}'
run_config "pred_batch" '{"algorithm":{"executor":"predictive","scheduler":"batch","planner":"default"}}'
run_config "guided_def" '{"algorithm":{"executor":"guided","scheduler":"batch","planner":"default"}}'
run_config "guided_cust" '{"algorithm":{"executor":"guided","scheduler":"batch","planner":"guided"}}'

echo "{}" > config.json

echo ""
echo "=== FULL BENCHMARK RESULTS (${TICKS} ticks) ==="
printf "%-18s" "Config"
for inst in "${INSTANCES[@]}"; do
    printf "%-14s" "$(basename "$inst" .json | cut -c1-13)"
done
echo ""
echo "$(printf '=%.0s' {1..88})"

for cfg_name in baseline pred_batch guided_def guided_cust; do
    printf "%-18s" "$cfg_name"
    for inst in "${INSTANCES[@]}"; do
        local NAME=$(basename "$inst" .json)
        local OUT="benchmarks/results/${NAME}_${cfg_name}.json"
        if [ -f "$OUT" ]; then
            local TASKS=$(python3 -c "import json; print(json.load(open('$OUT'))['numTaskFinished'])" 2>/dev/null || echo "ERR")
        else
            TASKS="---"
        fi
        printf "%-14s" "$TASKS"
    done
    echo ""
done
