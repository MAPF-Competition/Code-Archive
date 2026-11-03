#!/usr/bin/env bash
# DEV-only paired A/B for LORR_EXEC_BYPASS (the built, default-OFF executor
# congestion-bypass that flips a follower STOPped behind a LONG-FROZEN head to a
# provably-collision-free GO). A='' (off) vs B=on, same binary (env-gated), so
# no frozen-binary drift. Reports per-seed numTaskFinished + the [EXEC]
# congestion-hold fraction (STOP & not-in-delay) so the mechanism is visible.
set -uo pipefail
cd "$(dirname "$0")/.."
PROBLEM="${PROBLEM:-room}"
TICKS="${TICKS:-2100}"
WIN="${WIN:-2000:2100}"
SEEDS="${SEEDS:-1 2 3 4 5 6}"

run_arm() {  # $1=seed $2=bypass(on|off)
    local seed="$1" bypass="$2" env_extra=""
    [ "$bypass" = on ] && env_extra="LORR_EXEC_BYPASS=on"
    LORR_USE_PROVENANCE=1 LORR_EXEC_DUMP="$WIN" $env_extra \
        bash ./scripts/bench.sh --problem "$PROBLEM" --ticks "$TICKS" \
        --seed "$seed" --local --no-compile --allow-dirty >/dev/null 2>&1 || true
    ls -t results/runs/*/"$PROBLEM"*.log 2>/dev/null | head -1
}

stats() {  # $1=logfile -> "tasks conghold_pct"
    local L="$1"
    local tasks tot ch
    tasks=$(grep -c 'finishes task' "$L" 2>/dev/null || echo 0)
    tot=$(grep -c '^\[EXEC\]' "$L" 2>/dev/null || echo 0)
    ch=$(grep '^\[EXEC\]' "$L" 2>/dev/null | awk '$6=="cmd=1" && $7=="indelay=0"' | wc -l | tr -d ' ')
    local pct=0
    [ "$tot" -gt 0 ] && pct=$(awk "BEGIN{printf \"%.1f\", 100*$ch/$tot}")
    echo "$tasks $pct"
}

printf "%-5s %-8s %-8s %-8s %-12s %-12s %-8s\n" seed A_tasks B_tasks dTasks A_chold% B_chold% dGO
sumA=0; sumB=0; n=0
for s in $SEEDS; do
    LA=$(run_arm "$s" off); a=$(stats "$LA")
    LB=$(run_arm "$s" on);  b=$(stats "$LB")
    aT=${a% *}; aC=${a#* }; bT=${b% *}; bC=${b#* }
    d=$((bT - aT))
    dgo=$(awk "BEGIN{printf \"%+.1f\", $aC-$bC}")  # congestion-hold drop => GO gain
    printf "%-5s %-8s %-8s %-8s %-12s %-12s %-8s\n" "$s" "$aT" "$bT" "$d" "$aC" "$bC" "$dgo"
    sumA=$((sumA + aT)); sumB=$((sumB + bT)); n=$((n + 1))
done
[ "$n" -gt 0 ] && awk "BEGIN{printf \"MEAN  A=%.1f  B=%.1f  dTasks=%+.1f (%+.2f%%) over $n seeds\n\", $sumA/$n, $sumB/$n, ($sumB-$sumA)/$n, 100*($sumB-$sumA)/$sumA}"
