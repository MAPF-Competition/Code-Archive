#!/bin/bash
# Benchmark all executor strategies
# Usage: ./benchmarks/run_executor_bench.sh [ticks]

cd "$(dirname "$0")/.."
TICKS=${1:-1000}
CONFIGS=("baseline" "btpg" "chainpush" "predictive")
INSTANCES=(
    "example_problems/random.domain/random_32_32_20_100.json"
    "example_problems/warehouse.domain/warehouse_small_200.json"
)

mkdir -p benchmarks/results

for cfg in "${CONFIGS[@]}"; do
    for inst in "${INSTANCES[@]}"; do
        NAME=$(basename "$inst" .json)
        OUT="benchmarks/results/${NAME}_exec_${cfg}.json"

        # Write config
        cat > config.json << EOFCFG
{"algorithm":{"executor":"${cfg}","scheduler":"greedy","planner":"default"}}
EOFCFG

        echo -n "Running ${cfg} on ${NAME}... "
        ./build/lifelong --inputFile "$inst" -o "$OUT" -s "$TICKS" -c 3 > /dev/null 2>&1
        TASKS=$(python3 -c "import json; print(json.load(open('$OUT'))['numTaskFinished'])" 2>/dev/null)
        ERRORS=$(python3 -c "import json; print(json.load(open('$OUT'))['numPlannerErrors'])" 2>/dev/null)
        echo "tasks=$TASKS errors=$ERRORS"
    done
done

# Restore default config
echo "{}" > config.json

echo ""
echo "=== RESULTS SUMMARY ==="
printf "%-15s" "Executor"
for inst in "${INSTANCES[@]}"; do
    printf "%-25s" "$(basename "$inst" .json)"
done
echo ""
echo "$(printf '=%.0s' {1..65})"

for cfg in "${CONFIGS[@]}"; do
    printf "%-15s" "$cfg"
    for inst in "${INSTANCES[@]}"; do
        NAME=$(basename "$inst" .json)
        OUT="benchmarks/results/${NAME}_exec_${cfg}.json"
        TASKS=$(python3 -c "import json; print(json.load(open('$OUT'))['numTaskFinished'])" 2>/dev/null || echo "ERR")
        printf "%-25s" "$TASKS"
    done
    echo ""
done
