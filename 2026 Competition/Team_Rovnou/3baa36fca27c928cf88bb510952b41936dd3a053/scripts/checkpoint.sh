#!/bin/bash
# LORR26 Checkpoint Manager
# Usage:
#   ./scripts/checkpoint.sh list                     # List all checkpoints
#   ./scripts/checkpoint.sh show <name>              # Show checkpoint details
#   ./scripts/checkpoint.sh compare <name1> <name2>  # Compare two checkpoints
#   ./scripts/checkpoint.sh history                   # Show history CSV
#   ./scripts/checkpoint.sh delete <name>            # Delete a checkpoint
set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
RESULTS_DIR="$PROJECT_DIR/results"
CHECKPOINTS_DIR="$RESULTS_DIR/checkpoints"
BASELINE_DIR="$RESULTS_DIR/baseline"

ACTION="${1:-help}"

case "$ACTION" in
    list)
        echo "=== Checkpoints ==="
        if [ ! -d "$CHECKPOINTS_DIR" ] || [ -z "$(ls -A "$CHECKPOINTS_DIR" 2>/dev/null)" ]; then
            echo "  (none)"
            exit 0
        fi
        printf "%-40s | %-8s | %-6s | %s\n" "Name" "Git" "Tasks" "Time"
        echo "$(printf '%.0s-' {1..80})"
        for dir in "$CHECKPOINTS_DIR"/*/; do
            [ -d "$dir" ] || continue
            name=$(basename "$dir")
            if [ -f "$dir/meta.json" ]; then
                git_hash=$(python3 -c "import json; print(json.load(open('$dir/meta.json')).get('git_hash','?'))" 2>/dev/null || echo "?")
                total_time=$(python3 -c "import json; print(json.load(open('$dir/meta.json')).get('total_time_s','?'))" 2>/dev/null || echo "?")
            else
                git_hash="?"
                total_time="?"
            fi
            total_tasks=$(python3 -c "
import json, os
total = 0
for f in os.listdir('$dir'):
    if f.endswith('.json') and f != 'meta.json':
        try:
            d = json.load(open(os.path.join('$dir', f)))
            total += d.get('numTaskFinished', 0)
        except: pass
print(total)
" 2>/dev/null || echo "?")
            printf "%-40s | %-8s | %-6s | %ss\n" "$name" "$git_hash" "$total_tasks" "$total_time"
        done

        echo ""
        if [ -d "$BASELINE_DIR" ] && [ -f "$BASELINE_DIR/meta.json" ]; then
            baseline_tasks=$(python3 -c "
import json, os
total = 0
for f in os.listdir('$BASELINE_DIR'):
    if f.endswith('.json') and f != 'meta.json':
        try:
            d = json.load(open(os.path.join('$BASELINE_DIR', f)))
            total += d.get('numTaskFinished', 0)
        except: pass
print(total)
" 2>/dev/null || echo "?")
            echo "Baseline: $baseline_tasks tasks"
        fi
        ;;

    show)
        NAME="$2"
        if [ -z "$NAME" ]; then
            echo "Usage: checkpoint.sh show <name>"
            exit 1
        fi

        # Find checkpoint directory (partial match)
        FOUND=""
        for dir in "$CHECKPOINTS_DIR"/*"$NAME"*/; do
            [ -d "$dir" ] && FOUND="$dir" && break
        done

        if [ -z "$FOUND" ]; then
            echo "Checkpoint '$NAME' not found."
            exit 1
        fi

        echo "=== Checkpoint: $(basename "$FOUND") ==="
        if [ -f "$FOUND/meta.json" ]; then
            python3 -c "import json; d=json.load(open('$FOUND/meta.json')); [print(f'  {k}: {v}') for k,v in d.items()]"
        fi
        echo ""
        python3 "$SCRIPT_DIR/parse_output.py" --checkpoint "$FOUND" --baseline "$BASELINE_DIR"
        ;;

    compare)
        NAME1="$2"
        NAME2="$3"
        if [ -z "$NAME1" ] || [ -z "$NAME2" ]; then
            echo "Usage: checkpoint.sh compare <name1> <name2>"
            exit 1
        fi

        # Find directories
        DIR1="" DIR2=""
        for dir in "$CHECKPOINTS_DIR"/*"$NAME1"*/; do [ -d "$dir" ] && DIR1="$dir" && break; done
        for dir in "$CHECKPOINTS_DIR"/*"$NAME2"*/; do [ -d "$dir" ] && DIR2="$dir" && break; done

        # Also check "baseline" and "latest"
        [ "$NAME1" = "baseline" ] && DIR1="$BASELINE_DIR"
        [ "$NAME2" = "baseline" ] && DIR2="$BASELINE_DIR"
        [ "$NAME1" = "latest" ] && DIR1="$RESULTS_DIR/latest"
        [ "$NAME2" = "latest" ] && DIR2="$RESULTS_DIR/latest"

        if [ -z "$DIR1" ]; then echo "Checkpoint '$NAME1' not found."; exit 1; fi
        if [ -z "$DIR2" ]; then echo "Checkpoint '$NAME2' not found."; exit 1; fi

        echo "=== Comparison: $(basename "$DIR1") vs $(basename "$DIR2") ==="
        echo ""

        python3 -c "
import json, os, sys
sys.path.insert(0, '$SCRIPT_DIR')
from parse_output import parse_output

def load(d):
    r = {}
    for f in os.listdir(d):
        if f.endswith('.json') and f != 'meta.json':
            try: r[f.replace('.json','')] = parse_output(os.path.join(d, f))
            except: pass
    return r

r1, r2 = load('$DIR1'), load('$DIR2')
all_problems = sorted(set(list(r1.keys()) + list(r2.keys())))

hdr = f\"{'Problem':<28} | {'A Tasks':>7} | {'B Tasks':>7} | {'Delta':>7}\"
sep = '-' * len(hdr)
print(sep)
print(hdr)
print(sep)

t1_total, t2_total = 0, 0
for p in all_problems:
    t1 = r1.get(p, {}).get('numTaskFinished', 0)
    t2 = r2.get(p, {}).get('numTaskFinished', 0)
    t1_total += t1
    t2_total += t2
    if t1 > 0:
        delta = f'{((t2-t1)/t1)*100:+.1f}%'
    else:
        delta = 'N/A'
    print(f'{p:<28} | {t1:>7} | {t2:>7} | {delta:>7}')

print(sep)
if t1_total > 0:
    total_delta = f'{((t2_total-t1_total)/t1_total)*100:+.1f}%'
else:
    total_delta = 'N/A'
print(f\"{'TOTAL':<28} | {t1_total:>7} | {t2_total:>7} | {total_delta:>7}\")
print(sep)
print(f'A = $(basename "$DIR1")')
print(f'B = $(basename "$DIR2")')
"
        ;;

    history)
        HISTORY_FILE="$RESULTS_DIR/history.csv"
        if [ ! -f "$HISTORY_FILE" ]; then
            echo "No history yet. Run bench.sh first."
            exit 0
        fi
        echo "=== Benchmark History ==="
        column -t -s',' "$HISTORY_FILE" 2>/dev/null || cat "$HISTORY_FILE"
        ;;

    delete)
        NAME="$2"
        if [ -z "$NAME" ]; then
            echo "Usage: checkpoint.sh delete <name>"
            exit 1
        fi
        FOUND=""
        for dir in "$CHECKPOINTS_DIR"/*"$NAME"*/; do [ -d "$dir" ] && FOUND="$dir" && break; done
        if [ -z "$FOUND" ]; then
            echo "Checkpoint '$NAME' not found."
            exit 1
        fi
        echo "Deleting: $(basename "$FOUND")"
        rm -rf "$FOUND"
        echo "Done."
        ;;

    help|*)
        echo "LORR26 Checkpoint Manager"
        echo ""
        echo "Commands:"
        echo "  list                     List all checkpoints"
        echo "  show <name>              Show checkpoint details"
        echo "  compare <name1> <name2>  Compare two checkpoints"
        echo "  history                  Show benchmark history"
        echo "  delete <name>            Delete a checkpoint"
        echo ""
        echo "Special names: 'baseline', 'latest'"
        ;;
esac
