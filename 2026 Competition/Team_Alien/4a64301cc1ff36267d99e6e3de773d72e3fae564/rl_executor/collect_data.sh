#!/bin/bash
# Collect training data by running the baseline across multiple environments and delay seeds.
# Must compile with -DEXECUTOR_LOG_DATA=1 first.

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(dirname "$SCRIPT_DIR")"
DATA_DIR="$SCRIPT_DIR/data"
BUILD="$ROOT_DIR/build/lifelong"

mkdir -p "$DATA_DIR"

# Problem files to collect data from
PROBLEMS=(
    "example_problems/random.domain/random_32_32_20_100.json"
    "example_problems/warehouse.domain/warehouse_small_200.json"
)

# Number of runs per problem (different delay seeds handled by simulator)
NUM_RUNS=5

echo "=== Data Collection for RL Executor ==="
echo "Problems: ${#PROBLEMS[@]}"
echo "Runs per problem: $NUM_RUNS"
echo ""

for problem in "${PROBLEMS[@]}"; do
    problem_name=$(basename "$problem" .json)
    echo "--- $problem_name ---"

    for run in $(seq 1 $NUM_RUNS); do
        log_file="$DATA_DIR/${problem_name}_run${run}.csv"

        # The executor writes to rl_executor/data/executor_log.csv
        # We rename it after each run
        rm -f "$DATA_DIR/executor_log.csv"

        echo "  Run $run/$NUM_RUNS ..."
        cd "$ROOT_DIR"
        "$BUILD" --inputFile "$problem" -o /dev/null 2>/dev/null

        # Move the log file
        if [ -f "$DATA_DIR/executor_log.csv" ]; then
            mv "$DATA_DIR/executor_log.csv" "$log_file"
            lines=$(wc -l < "$log_file")
            echo "    -> $log_file ($lines lines)"
        else
            echo "    WARNING: No log file produced"
        fi
    done
done

echo ""
echo "=== Data collection complete ==="
total_lines=$(cat "$DATA_DIR"/*.csv 2>/dev/null | wc -l)
echo "Total data: $total_lines lines across $(ls "$DATA_DIR"/*.csv 2>/dev/null | wc -l) files"
