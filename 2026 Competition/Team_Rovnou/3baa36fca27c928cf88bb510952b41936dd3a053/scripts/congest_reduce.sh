#!/usr/bin/env bash
# DEV-only diagnostic reducer: collapse each map's stall-probe solver log into a
# compact .diag.txt (TICKACT fleet-activity series + STALLTOP hot cells + STALL
# door/unassigned breakdown + throughput). Not part of the build or submission.
set -uo pipefail
cd "$(dirname "$0")/.."
mkdir -p results/congest
rm -f results/congest/*.diag.txt

for m in random warehouse city game maze room iron_mini; do
  L=$(ls -t results/runs/*/"$m".log 2>/dev/null | head -1)
  [ -z "$L" ] && { echo "skip $m (no log)"; continue; }
  OUT="results/congest/$m.diag.txt"
  {
    echo "=== MAP=$m LOG=$L ==="
    echo "--- instance/agents ---"
    grep -iE "team_?size|num_of_agents|agents|\.json" "$L" | head -4
    echo "--- TICKACT (per-tick fleet activity over window) ---"
    grep '^\[TICKACT\]' "$L"
    echo "--- STALLTOP (hottest stall cells) ---"
    grep '^\[STALLTOP\]' "$L"
    echo "--- STALL breakdown ---"
    total=$(grep -c '^\[STALL\]' "$L")
    d1=$(grep '^\[STALL\]' "$L" | grep -c 'door=1')
    d0=$(grep '^\[STALL\]' "$L" | grep -c 'door=0')
    un=$(grep '^\[STALL\]' "$L" | grep -cF 'goal=(-1,-1)')
    echo "stall_lines_total=$total"
    echo "stall_door1=$d1"
    echo "stall_door0=$d0"
    echo "stall_unassigned_goal=$un"
    echo "--- STALL sample (first 30) ---"
    grep '^\[STALL\]' "$L" | head -30
    echo "--- throughput ---"
    echo "finish_lines_total=$(grep -c 'finishes task' "$L")"
    printf 'last_finish: '
    grep 'finishes task' "$L" | tail -1
    echo "--- summary.txt (if present) ---"
    sib=$(dirname "$L")/summary.txt
    [ -f "$sib" ] && grep -iE "$m|total|task|score" "$sib" | head -8
  } > "$OUT"
  echo "wrote $OUT ($(wc -l < "$OUT") lines)"
done
