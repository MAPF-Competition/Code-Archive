#!/bin/bash
# Collect MCP trajectory data on all new main round maps for hindsight training.
set -e
cd "$(dirname "$0")/.."

OUTDIR="rl_executor/data/all_maps_v3"
LOGFILE="rl_executor/data/executor_log.csv"
TICKS=3000

mkdir -p "$OUTDIR"

maps=(
    "example_problems/random.domain/random-example_400.json"
    "example_problems/maze.domain/maze-example_40.json"
    "example_problems/room.domain/room-example_150.json"
    "example_problems/city.domain/bos-example_600.json"
    "example_problems/game.domain/orz-example_1800.json"
    "example_problems/warehouse.domain/fulfill-example_2500.json"
    "example_problems/iron_harvest.domain/iron-example_10000.json"
)

names=(
    "random-64-64-10"
    "maze-32-32-2"
    "room-64-64-16"
    "boston-256"
    "orz900d"
    "warehouse-long-corridor"
    "iron-harvest"
)

for i in "${!maps[@]}"; do
    map="${maps[$i]}"
    name="${names[$i]}"
    outcsv="$OUTDIR/${name}.csv"

    echo "=== Collecting $name ==="
    rm -f "$LOGFILE"

    timeout 600 ./build/lifelong -i "$map" -o "/tmp/collect_${name}.json" -s "$TICKS" -c 3 -d 3 2>&1 | grep -E "TaskScheduler|timetick=0" | head -2

    if [ -f "$LOGFILE" ]; then
        rows=$(wc -l < "$LOGFILE")
        mv "$LOGFILE" "$outcsv"
        echo "  Saved $outcsv ($rows rows)"
    else
        echo "  WARNING: No data produced for $name"
    fi

    if [ -f "/tmp/collect_${name}.json" ]; then
        python3 -c "import json; d=json.load(open('/tmp/collect_${name}.json')); print(f'  Tasks: {d[\"numTaskFinished\"]}, Planner errors: {d[\"numPlannerErrors\"]}')"
    fi
    echo ""
done

echo "=== Data collection summary ==="
for f in "$OUTDIR"/*.csv; do
    name=$(basename "$f")
    rows=$(wc -l < "$f")
    echo "  $name: $rows rows"
done
