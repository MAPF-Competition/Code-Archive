#!/bin/bash
# Chaos test: sweep executors × maps × delay levels
# Usage: cd LORR26_Onsraa && bash example_problems/stress_tests/run_chaos.sh

set -e

BINARY="./build/lifelong"
OUTDIR="example_problems/stress_tests/results"
mkdir -p "$OUTDIR"

# Maps and their configs
declare -a RANDOM_CONFIGS=(
    "example_problems/random.domain/random_32_32_20_100.json|random_pDelay002"
    "example_problems/stress_tests/random_32_32_20_100_pDelay005.json|random_pDelay005"
    "example_problems/stress_tests/random_32_32_20_100_pDelay010.json|random_pDelay010"
)

declare -a WAREHOUSE_CONFIGS=(
    "example_problems/warehouse.domain/warehouse_small_200.json|warehouse_pDelay002"
    "example_problems/stress_tests/warehouse_small_200_pDelay005.json|warehouse_pDelay005"
    "example_problems/stress_tests/warehouse_small_200_pDelay010.json|warehouse_pDelay010"
)

EXECUTORS=("predictive" "chainpush" "baseline")
SCHEDULER="batch"
PLANNER="default"

# Common params: 5s preprocess, 1s plan, 100ms tick, 500 sim steps, summary output
COMMON_ARGS="-p 5000 -t 1000 -a 100 -s 500 -c 3"

echo "=== LORR 2026 Chaos Test ==="
echo "Executors: ${EXECUTORS[*]}"
echo "Scheduler: $SCHEDULER, Planner: $PLANNER"
echo "Sim steps: 500, Plan interval: 1000ms"
echo ""

for EXEC in "${EXECUTORS[@]}"; do
    echo "--- Executor: $EXEC ---"

    # Write config
    cat > config.json <<EOF
{"algorithm":{"executor":"$EXEC","scheduler":"$SCHEDULER","planner":"$PLANNER"}}
EOF

    for entry in "${RANDOM_CONFIGS[@]}" "${WAREHOUSE_CONFIGS[@]}"; do
        IFS='|' read -r INPUT LABEL <<< "$entry"
        OUTFILE="$OUTDIR/${EXEC}_${LABEL}.json"
        echo -n "  $LABEL ... "
        if $BINARY -i "$INPUT" -o "$OUTFILE" $COMMON_ARGS 2>&1 | tail -1; then
            echo " done"
        else
            echo " FAILED"
        fi
    done
    echo ""
done

# Extract results
echo ""
echo "=== RESULTS SUMMARY ==="
echo ""
printf "%-12s %-20s %s\n" "Executor" "Config" "Tasks Completed"
printf "%-12s %-20s %s\n" "--------" "------" "---------------"

for EXEC in "${EXECUTORS[@]}"; do
    for entry in "${RANDOM_CONFIGS[@]}" "${WAREHOUSE_CONFIGS[@]}"; do
        IFS='|' read -r INPUT LABEL <<< "$entry"
        OUTFILE="$OUTDIR/${EXEC}_${LABEL}.json"
        if [ -f "$OUTFILE" ]; then
            # Extract numTaskFinished from output JSON
            TASKS=$(python3 -c "import json; d=json.load(open('$OUTFILE')); print(d.get('numTaskFinished', d.get('taskFinished', 'N/A')))" 2>/dev/null || echo "N/A")
            printf "%-12s %-20s %s\n" "$EXEC" "$LABEL" "$TASKS"
        else
            printf "%-12s %-20s %s\n" "$EXEC" "$LABEL" "MISSING"
        fi
    done
done

# Cleanup config
rm -f config.json
