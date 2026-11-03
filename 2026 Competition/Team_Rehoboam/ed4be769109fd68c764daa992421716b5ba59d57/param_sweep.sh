#!/bin/bash
# Parameter sweep script for local-online alignment testing.
# Tests the planner with different agentCounter, numTasksReveal, and CLI
# parameters to verify robustness across the range of possible online settings.
#
# Usage: bash param_sweep.sh [map_json_path]
#   Default map: ./guess_errands/maze.domain/maze-example_50.json

set -e

MAP_JSON="${1:-./guess_errands/maze.domain/maze-example_50.json}"
SIM_TIME=5000
OUT_DIR="./param_sweep_results"
BINARY="./build/lifelong"

mkdir -p "$OUT_DIR"

echo "============================================"
echo "Parameter Sweep for Local-Online Alignment"
echo "Map: $MAP_JSON"
echo "Simulation time: $SIM_TIME"
echo "============================================"

MAP_DIR=$(dirname "$MAP_JSON")
MAP_BASE=$(basename "$MAP_JSON" .json)

# Sweep 1: Different agentCounter values
echo ""
echo "=== Sweep 1: agentCounter variation ==="
for COUNTER in 3 5 10; do
    echo "Running agentCounter=$COUNTER ..."
    TMP_JSON="${MAP_DIR}/_sweep_counter_${COUNTER}.json"
    python3 -c "
import json
with open('$MAP_JSON') as f:
    data = json.load(f)
data['agentCounter'] = $COUNTER
with open('$TMP_JSON', 'w') as f:
    json.dump(data, f)
"
    $BINARY \
        --inputFile "$TMP_JSON" \
        --simulationTime "$SIM_TIME" \
        --output "$OUT_DIR/${MAP_BASE}_counter_${COUNTER}.json" \
        --logFile "$OUT_DIR/${MAP_BASE}_counter_${COUNTER}.log" \
        --logDetailLevel 3 \
        2>&1 | tail -1
    python3 -c "
import json
with open('$OUT_DIR/${MAP_BASE}_counter_${COUNTER}.json') as f:
    d = json.load(f)
print(f'  agentCounter=$COUNTER: tasks={d[\"numTaskFinished\"]}, errors={d.get(\"numPlannerErrors\",0)}, timeouts={d.get(\"numEntryTimeouts\",0)}')
"
    rm -f "$TMP_JSON"
done

# Sweep 2: Different numTasksReveal values
echo ""
echo "=== Sweep 2: numTasksReveal variation ==="
for REVEAL in 1.0 1.5 2.0; do
    echo "Running numTasksReveal=$REVEAL ..."
    TMP_JSON="${MAP_DIR}/_sweep_reveal_${REVEAL}.json"
    python3 -c "
import json
with open('$MAP_JSON') as f:
    data = json.load(f)
data['numTasksReveal'] = $REVEAL
with open('$TMP_JSON', 'w') as f:
    json.dump(data, f)
"
    $BINARY \
        --inputFile "$TMP_JSON" \
        --simulationTime "$SIM_TIME" \
        --output "$OUT_DIR/${MAP_BASE}_reveal_${REVEAL}.json" \
        --logFile "$OUT_DIR/${MAP_BASE}_reveal_${REVEAL}.log" \
        --logDetailLevel 3 \
        2>&1 | tail -1
    python3 -c "
import json
with open('$OUT_DIR/${MAP_BASE}_reveal_${REVEAL}.json') as f:
    d = json.load(f)
print(f'  numTasksReveal=$REVEAL: tasks={d[\"numTaskFinished\"]}, errors={d.get(\"numPlannerErrors\",0)}, timeouts={d.get(\"numEntryTimeouts\",0)}')
"
    rm -f "$TMP_JSON"
done

# Sweep 3: Different communication time limits
echo ""
echo "=== Sweep 3: planCommTimeLimit variation ==="
for COMM in 500 1000 2000; do
    echo "Running planCommTimeLimit=$COMM ..."
    $BINARY \
        --inputFile "$MAP_JSON" \
        --simulationTime "$SIM_TIME" \
        --planCommTimeLimit "$COMM" \
        --output "$OUT_DIR/${MAP_BASE}_comm_${COMM}.json" \
        --logFile "$OUT_DIR/${MAP_BASE}_comm_${COMM}.log" \
        --logDetailLevel 3 \
        2>&1 | tail -1
    python3 -c "
import json
with open('$OUT_DIR/${MAP_BASE}_comm_${COMM}.json') as f:
    d = json.load(f)
print(f'  planCommTimeLimit=$COMM: tasks={d[\"numTaskFinished\"]}, errors={d.get(\"numPlannerErrors\",0)}, timeouts={d.get(\"numEntryTimeouts\",0)}')
"
done

echo ""
echo "============================================"
echo "Summary of all results:"
echo "============================================"
for F in "$OUT_DIR"/*.json; do
    python3 -c "
import json, os
with open('$F') as f:
    d = json.load(f)
name = os.path.basename('$F').replace('.json','')
print(f'{name}: tasks={d[\"numTaskFinished\"]:>6}, errors={d.get(\"numPlannerErrors\",0):>2}, timeouts={d.get(\"numEntryTimeouts\",0):>2}, maxCounter={d.get(\"agentMaxCounter\",\"?\")}')"
done
