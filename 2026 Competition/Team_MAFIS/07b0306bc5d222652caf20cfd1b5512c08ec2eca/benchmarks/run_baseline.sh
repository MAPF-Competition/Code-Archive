#!/bin/bash
# Quick baseline benchmark for all example domains
# Usage: ./benchmarks/run_baseline.sh [sim_ticks]

SIM_TICKS=${1:-1000}
BUILD_DIR="./build"
OUTPUT_DIR="./benchmarks/results"
mkdir -p "$OUTPUT_DIR"

INSTANCES=(
    "example_problems/random.domain/random_32_32_20_100.json"
    "example_problems/city.domain/paris_1_256_250.json"
    "example_problems/game.domain/brc202d_500.json"
    "example_problems/warehouse.domain/warehouse_small_200.json"
    "example_problems/warehouse.domain/warehouse_large_5000.json"
    "example_problems/warehouse.domain/sortation_large_2000.json"
)

echo "=== LORR 2026 Baseline Benchmark ==="
echo "Sim ticks: $SIM_TICKS"
echo ""

for INPUT in "${INSTANCES[@]}"; do
    NAME=$(basename "$INPUT" .json)
    OUTPUT="$OUTPUT_DIR/${NAME}_baseline.json"

    echo -n "Running $NAME... "
    START_TIME=$(date +%s)

    "$BUILD_DIR/lifelong" --inputFile "$INPUT" -o "$OUTPUT" -s "$SIM_TICKS" -c 3 2>&1 | grep -E "numTaskFinished|error" || true

    END_TIME=$(date +%s)
    ELAPSED=$((END_TIME - START_TIME))

    # Extract tasks finished from output JSON
    TASKS=$(python3 -c "import json; print(json.load(open('$OUTPUT'))['numTaskFinished'])" 2>/dev/null || echo "ERROR")

    echo "Tasks: $TASKS | Time: ${ELAPSED}s"
done

echo ""
echo "=== Summary ==="
for INPUT in "${INSTANCES[@]}"; do
    NAME=$(basename "$INPUT" .json)
    OUTPUT="$OUTPUT_DIR/${NAME}_baseline.json"
    if [ -f "$OUTPUT" ]; then
        python3 -c "
import json
d=json.load(open('$OUTPUT'))
print(f'  {\"$NAME\":<35} tasks={d[\"numTaskFinished\"]:>5}  makespan={d[\"makespan\"]:>5}  errors={d[\"numPlannerErrors\"]}')
" 2>/dev/null
    fi
done
