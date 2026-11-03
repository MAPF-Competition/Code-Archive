#!/bin/bash
# Run benchmark suite against all example problems
# Usage: bash scripts/benchmark.sh [timeout_per_test_seconds]

set -e

TIMEOUT="${1:-120}"
PROJECT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
RESULTS_DIR="${PROJECT_DIR}/benchmarks/results"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
SUMMARY_FILE="${RESULTS_DIR}/summary_${TIMESTAMP}.txt"

mkdir -p "$RESULTS_DIR"

PROBLEMS=(
    "example_problems/random.domain/random_32_32_20_100.json"
    "example_problems/warehouse.domain/warehouse_small_200.json"
    "example_problems/city.domain/paris_1_256_250.json"
    "example_problems/game.domain/brc202d_500.json"
)

echo "=== LoRR MAPF Benchmark Suite ==="
echo "Timestamp: ${TIMESTAMP}"
echo "Timeout per test: ${TIMEOUT}s"
echo ""

cd "$PROJECT_DIR"

if [ ! -f "./build/lifelong" ]; then
    echo "ERROR: Binary not found. Run scripts/build.sh first."
    exit 1
fi

echo "Problem | Status | Duration" > "$SUMMARY_FILE"
echo "--------|--------|--------" >> "$SUMMARY_FILE"

for problem in "${PROBLEMS[@]}"; do
    name=$(basename "$problem" .json)
    output_file="${RESULTS_DIR}/${name}_${TIMESTAMP}.json"
    log_file="${RESULTS_DIR}/${name}_${TIMESTAMP}.log"

    echo "--- Testing: ${name} ---"
    START_TIME=$(date +%s)

    if timeout "$TIMEOUT" ./build/lifelong --inputFile "$problem" -o "$output_file" 2>&1 | tee "$log_file"; then
        END_TIME=$(date +%s)
        DURATION=$((END_TIME - START_TIME))
        echo "${name} | PASS | ${DURATION}s" >> "$SUMMARY_FILE"
        echo "  PASS (${DURATION}s)"
    else
        END_TIME=$(date +%s)
        DURATION=$((END_TIME - START_TIME))
        echo "${name} | FAIL/TIMEOUT | ${DURATION}s" >> "$SUMMARY_FILE"
        echo "  FAIL/TIMEOUT (${DURATION}s)"
    fi
    echo ""
done

echo "=== Benchmark Complete ==="
echo "Summary: ${SUMMARY_FILE}"
cat "$SUMMARY_FILE"
