#!/usr/bin/env bash
# iron_thread_ladder.sh -- guide-SUPPLY thread ladder for the 32-core bench box.
#
# The memory-mandated day-1 gate (project_session_close_compute_bound), re-based
# to n=1-VALID structural reads: instead of task-throughput monotonicity (needs
# seeds the 1-2h session does not have), each cell records the guide-path SUPPLY
# counters and phase split:
#   guide_paths_processed / guide_paths_required   ([PROF_COUNTER], ProfTimer.h)
#   guide_astar_ms / frank_wolfe_ms                ([PROF_TICK] means, TIMER1 474dbe3)
#   max_rss_mb, cpu_pct                            (/usr/bin/time -v)
# Verdict rule (decision tree TC+39): processed(T) RISING with CPU% => the
# guide-parallel axis is OPEN (FW-decouple next); FLAT while RestartsPar scales
# => the flow-apply COUPLING is guilty, hardware innocent.
#
# Parser contract (verified against HEAD):
#   [PROF_TICK] tick=%d phase=%s us=%lld ms=%.3f     (flushed at clean exit)
#   [PROF_COUNTER] name=%s value=%lld                (flushed at clean exit)
#   bench.sh sets LORR_PROF=1 by default; we ALSO set LORR_GUIDE_LOG=on for
#   streamed [GUIDELOG] lines that survive a crash/OOM mid-run.
#
# Modes:
#   --isolated : run cells sequentially, whole box (default)
#   --paired 'problem:T:cpuset;problem:T:cpuset' : run tuples CONCURRENTLY,
#              each under taskset -c <cpuset> (caller must pass physically
#              disjoint, sibling-complete sets -- see results/topology.txt).
# Usage:
#   bash scripts/iron_thread_ladder.sh --isolated \
#     --problems 'iron_harvest' --threads '1 8 16' --ticks 300
#   bash scripts/iron_thread_ladder.sh \
#     --paired 'iron_proxy_6000:8:0-7;iron_mini:8:8-15' --ticks 300
set -uo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
mkdir -p results
CSV="results/ladder.csv"
[ -f "$CSV" ] || echo "problem,T,run_id,guide_paths_processed,guide_paths_required,guide_astar_ms,frank_wolfe_ms,max_rss_mb,cpu_pct,deadline_flag,notes" > "$CSV"

MODE="isolated"
PROBLEMS=""
THREADS=""
TICKS=300
PAIRED=""
NOTES=""
while [ $# -gt 0 ]; do
    case "$1" in
        --isolated) MODE="isolated"; shift ;;
        --paired) MODE="paired"; PAIRED="$2"; shift 2 ;;
        --problems) PROBLEMS="$2"; shift 2 ;;
        --threads) THREADS="$2"; shift 2 ;;
        --ticks) TICKS="$2"; shift 2 ;;
        --notes) NOTES="$2"; shift 2 ;;
        *) echo "unknown arg: $1" >&2; exit 2 ;;
    esac
done

# /usr/bin/time -v is GNU-only (present on the box via the `time` package,
# absent on macOS). Degrade to no-timing locally so smokes still run.
if /usr/bin/time -v true >/dev/null 2>&1; then
    TIME_CMD="/usr/bin/time -v"
else
    TIME_CMD=""
fi

# Mean of [PROF_TICK] ms for one phase name in a log file (empty -> NA).
phase_mean() { # $1=log $2=phase
    grep -E "\[PROF_TICK\] .*phase=$2 " "$1" 2>/dev/null \
        | sed -E 's/.* ms=([0-9.]+).*/\1/' \
        | awk '{s+=$1;n++} END{if(n>0) printf "%.1f", s/n; else printf "NA"}'
}
counter_val() { # $1=log $2=counter name
    local v
    v="$(grep -E "\[PROF_COUNTER\] name=$2 " "$1" 2>/dev/null | tail -1 \
        | sed -nE 's/.*value=([0-9]+).*/\1/p')"
    case "$v" in ''|*[!0-9]*) echo "NA" ;; *) echo "$v" ;; esac
}
time_v_field() { # $1=log $2=regex  -> numeric tail or NA
    local v
    v="$(grep -E "$2" "$1" 2>/dev/null | tail -1 | grep -oE '[0-9]+' | tail -1)"
    echo "${v:-NA}"
}

run_cell() { # $1=problem $2=T $3=cpuset(''=none) $4=extra_note
    local problem="$1" T="$2" cpuset="$3" note="$4"
    local log="results/ladder_${problem}_T${T}.log"
    local pin=""
    [ -n "$cpuset" ] && pin="taskset -c $cpuset"
    echo "==> ladder cell problem=$problem T=$T ticks=$TICKS cpuset=${cpuset:-none}" >&2
    local start_epoch
    start_epoch="$(date +%s)"
    LORR_GUIDE_PAR=on LORR_GUIDE_PAR_T="$T" LORR_GUIDE_LOG=on \
        $TIME_CMD $pin bash scripts/bench.sh \
        --problem "$problem" --ticks "$TICKS" --local --no-compile --allow-dirty \
        > "$log" 2>&1
    local rc=$?
    local run_id
    run_id="$(ls -td results/runs/*/ 2>/dev/null | head -1)"
    run_id="$(basename "${run_id:-NA}" | tr -d '\n,')"
    # PROF lines live in the SIM log under results/latest/ (bench.sh redirects
    # the lifelong stderr there); /usr/bin/time -v output lands in $log.
    local simlog
    simlog="$(ls -t results/latest/${problem}*.log 2>/dev/null | head -1)"
    simlog="${simlog:-$log}"
    # Staleness guard: a failed cell must not parse the PREVIOUS run's simlog.
    local mtime
    mtime="$(stat -c %Y "$simlog" 2>/dev/null || stat -f %m "$simlog" 2>/dev/null || echo 0)"
    [ "$mtime" -lt "$start_epoch" ] && simlog="$log"
    local processed required astar fw rss_kb cpu deadline
    processed="$(counter_val "$simlog" guide_paths_processed)"
    required="$(counter_val "$simlog" guide_paths_required)"
    astar="$(phase_mean "$simlog" guide_astar)"
    fw="$(phase_mean "$simlog" frank_wolfe)"
    rss_kb="$(time_v_field "$log" 'Maximum resident set size')"
    cpu="$(time_v_field "$log" 'Percent of CPU this job got')"
    deadline="$(grep -ciE 'TICKBUDGET|deadline overrun' "$simlog" 2>/dev/null | head -1)"
    deadline="${deadline:-0}"
    local rss_mb="NA"
    [ "$rss_kb" != "NA" ] && rss_mb=$((rss_kb / 1024))
    local flags="$note"
    [ $rc -ne 0 ] && flags="${flags}+EXIT${rc}"
    echo "$problem,$T,$run_id,$processed,$required,$astar,$fw,$rss_mb,$cpu,$deadline,${flags:-ok}" >> "$CSV"
    echo "    row: processed=$processed/$required astar=${astar}ms fw=${fw}ms rss=${rss_mb}MB cpu=${cpu}% exit=$rc" >&2
}

if [ "$MODE" = "isolated" ]; then
    [ -n "$PROBLEMS" ] && [ -n "$THREADS" ] || { echo "need --problems + --threads" >&2; exit 2; }
    for p in $PROBLEMS; do
        for t in $THREADS; do
            run_cell "$p" "$t" "" "${NOTES:-isolated}"
        done
    done
else
    # paired: concurrent tuples on disjoint cpusets
    IFS=';' read -ra TUPLES <<< "$PAIRED"
    pids=()
    for tu in "${TUPLES[@]}"; do
        IFS=':' read -r p t cs <<< "$tu"
        run_cell "$p" "$t" "$cs" "${NOTES:-paired+contended}" &
        pids+=($!)
    done
    for pid in "${pids[@]}"; do wait "$pid"; done
fi
echo "ladder complete -> $CSV" >&2
