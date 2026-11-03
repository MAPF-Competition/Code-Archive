#!/usr/bin/env bash
# Paired A/B benchmark harness.
#
# Runs two solver configurations (selected via LORR_* environment knobs —
# same binary, no recompilation between arms) over an identical set of
# delay seeds, interleaved in ABBA order so slow host-load drift cancels,
# then reports paired statistics (mean delta, 95% CI, sign test).
#
# Usage:
#   ./scripts/ab_bench.sh "<envA>" "<envB>" --problem P [options]
#
#   envA / envB   space-separated env assignments for each arm, or "" for
#                 the plain configuration, e.g.:
#                   ./scripts/ab_bench.sh "" "LORR_REASSIGN=off" \
#                       --problem random --seeds 8
#
# Options:
#   --problem P        Problem name (required; see bench.sh get_input_file)
#   --ticks N          Simulation ticks (default 1000)
#   --seeds K          Number of delay seeds (default 6)
#   --time-scale S     Removed. Production-equivalent timing is mandatory.
#   --delay-profile high   Official-range stress delays
#   --local            Run on host instead of Docker
#   --allow-dirty      Forward bench.sh dirty-tree override to all arms
#   --expect-a K=V,... Required [Knobs] banner contract for arm A
#   --expect-b K=V,... Required [Knobs] banner contract for arm B
#
# Timing-compressed screening has been removed; paired runs use production-
# equivalent timing unless a real --plan-comm scenario is added to bench.sh.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

# NB: an empty string is a VALID arm (the plain configuration), so test the
# argument count instead of ${1:?}, which also rejects empty values.
if [ $# -lt 2 ]; then
    echo "usage: ab_bench.sh \"<envA>\" \"<envB>\" --problem P [options]" >&2
    exit 1
fi
ENV_A="$1"
ENV_B="$2"
shift 2

PROBLEM=""
TICKS=1000
SEEDS=6
DELAY_PROFILE=""
LOCAL_FLAG=""
DIRTY_FLAG=""
# Default PARALLEL: the user's standing requirement is <=10-20 min per
# decision. jobs=auto resolves to the memory-capped maximum (16GB
# invariant / per-run cap); serial requires explicit --jobs 1.
JOBS=auto
ALLOW_SAME=0
EXPECT_A=""
EXPECT_B=""
EXPECT_A_SET=0
EXPECT_B_SET=0

while [ $# -gt 0 ]; do
    case "$1" in
        --problem) PROBLEM="$2"; shift 2 ;;
        --ticks) TICKS="$2"; shift 2 ;;
        --seeds) SEEDS="$2"; shift 2 ;;
        --time-scale)
            echo "ERROR: --time-scale has been removed; use production-equivalent timing." >&2
            exit 1
            ;;
        --delay-profile) DELAY_PROFILE="$2"; shift 2 ;;
        --local) LOCAL_FLAG="--local"; shift ;;
        --allow-dirty) DIRTY_FLAG="--allow-dirty"; shift ;;
        --jobs) JOBS="$2"; shift 2 ;;
        --allow-same) ALLOW_SAME=1; shift ;;
        --expect-a) EXPECT_A="$2"; EXPECT_A_SET=1; shift 2 ;;
        --expect-b) EXPECT_B="$2"; EXPECT_B_SET=1; shift 2 ;;
        *) echo "Unknown option: $1" >&2; exit 1 ;;
    esac
done

if [ -z "$PROBLEM" ]; then
    echo "ERROR: --problem is required" >&2
    exit 1
fi
if [ "$EXPECT_A_SET" != 1 ] || [ "$EXPECT_B_SET" != 1 ] ||
     [ -z "$EXPECT_A" ] || [ -z "$EXPECT_B" ]; then
    echo "ERROR: --expect-a and --expect-b are required" >&2
    exit 1
fi

LABEL_A="${ENV_A:-base}"
LABEL_B="${ENV_B:-base}"
LABEL_A="${LABEL_A// /;}"
LABEL_B="${LABEL_B// /;}"
if [ "$LABEL_A" = "$LABEL_B" ] && [ "$ALLOW_SAME" != 1 ]; then
    echo "ERROR: both arms have identical configuration '$LABEL_A'" >&2
    echo "       (--allow-same permits this for parity validation)" >&2
    exit 1
fi

BENCH_OPTS=(--problem "$PROBLEM" --ticks "$TICKS" --no-compile)
SUFFIX="_s"
if [ -n "$DELAY_PROFILE" ]; then
    BENCH_OPTS+=(--delay-profile "$DELAY_PROFILE")
    SUFFIX="_dhigh_s"
fi
if [ -n "$LOCAL_FLAG" ]; then BENCH_OPTS+=("$LOCAL_FLAG"); fi

AB_DIR="$PROJECT_DIR/results/ab"
mkdir -p "$AB_DIR"
CSV="$AB_DIR/${PROBLEM}_$(date +%Y%m%d_%H%M%S).csv"
echo "seed,label,tasks" > "$CSV"

if [ "${AB_SKIP_COMPILE:-0}" = "1" ]; then
    echo "==> Using suite-level shared binary (AB_SKIP_COMPILE=1)"
else
    echo "==> Compiling once (shared binary for both arms)"
    bash "$SCRIPT_DIR/bench.sh" --compile-only $LOCAL_FLAG $DIRTY_FLAG
fi

run_arm() {
    local envs="$1" label="$2" seed="$3" expect="$4"
    if [ -n "$envs" ] && [ "$envs" != "base" ]; then
        # shellcheck disable=SC2086
        env $envs bash "$SCRIPT_DIR/bench.sh" "${BENCH_OPTS[@]}" \
            --seed "$seed" --expect "$expect" $DIRTY_FLAG >/dev/null
    else
        bash "$SCRIPT_DIR/bench.sh" "${BENCH_OPTS[@]}" \
            --seed "$seed" --expect "$expect" $DIRTY_FLAG >/dev/null
    fi
    local out="$PROJECT_DIR/results/latest/${PROBLEM}${SUFFIX}${seed}.json"
    local runlog="$PROJECT_DIR/results/latest/${PROBLEM}${SUFFIX}${seed}.log"
    # Abort the whole experiment if the solver's [Knobs] banner contradicts
    # this arm's intended configuration (the 2026-06-11 silent-inert-knob
    # incident invalidated a full day of ablations).
    if ! python3 "$SCRIPT_DIR/verify_knobs.py" "$runlog" "$envs"; then
        echo "FATAL: knob verification failed for arm '$label' seed $seed" >&2
        exit 1
    fi
    if ! python3 "$SCRIPT_DIR/verify_knobs.py" --expect "$runlog" "$expect"; then
        echo "FATAL: expect verification failed for arm '$label' seed $seed" >&2
        exit 1
    fi
    local tasks
    tasks=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['numTaskFinished'])" "$out")
    echo "${seed},${label},${tasks}" >> "$CSV"
    echo "    seed=$seed $label tasks=$tasks"
}

# Parallel mode (audit-corrected design, 2026-06-11): seeds fan out
# across slots; WITHIN a slot the two arms of a seed run SEQUENTIALLY on
# the SAME dedicated cpuset (identical CPU budget => no arm cross-coupling
# via shared L3/bandwidth; the memory-heavier arm cannot gain), with ABBA
# alternation by seed parity for drift. Each slot owns a private RUN_DIR
# (bench.sh rm -rf isolation) and skips post-processing (single-writer
# DuckDB at the end). Slot k uses cpus 2+4k..5+4k; cores 0-1 reserved for
# the host. Memory invariant: JOBS x LORR_PAR_MEM <= 16GB on the 19GB
# host (caps, not expected peaks — the 4x host-death lesson).
if [ "$JOBS" = auto ]; then JOBS=99; fi
if [ "$JOBS" -gt 1 ]; then
    # warehouse-2500 @3000t OOMs under 4.5g (lazy heuristic tables);
    # 6g never OOMed across 36 serial sweep runs => default cap 6g, and
    # JOBS auto-clamps so JOBS x cap <= 16GB (19GB host, 3GB reserved).
    PAR_MEM="${LORR_PAR_MEM:-6g}"
    if [ "$JOBS" = auto ]; then JOBS=99; fi  # clamp below resolves it
    mem_mb=$(echo "$PAR_MEM" | sed -E 's/g$/*1024/; s/m$//' | bc)
    max_jobs=$((16384 / mem_mb))
    if [ "$max_jobs" -lt 1 ]; then max_jobs=1; fi
    if [ "$JOBS" -gt "$max_jobs" ]; then
        echo "==> clamping jobs $JOBS -> $max_jobs (JOBS x $PAR_MEM <= 16GB invariant)"
        JOBS=$max_jobs
    fi
    echo "==> parallel mode: $JOBS slots, A/B sequential per seed, mem cap $PAR_MEM"
    for s in $(seq 0 $((JOBS - 1))); do
        rm -rf "$PROJECT_DIR/results/latest_slot${s}"
        mkdir -p "$PROJECT_DIR/results/latest_slot${s}"
    done
    slot_worker() {
        local slot="$1"
        local cpus="$((2 + slot*4))-$((5 + slot*4))"
        local rundir="$PROJECT_DIR/results/latest_slot${slot}"
        local seed
        for seed in $(seq $((slot + 1)) "$JOBS" "$SEEDS"); do
            local first="$ENV_A" second="$ENV_B" lf="A" ls="B"
            local first_expect="$EXPECT_A" second_expect="$EXPECT_B"
            if [ $((seed % 2)) -eq 0 ]; then
                first="$ENV_B"; second="$ENV_A"; lf="B"; ls="A"
                first_expect="$EXPECT_B"; second_expect="$EXPECT_A"
            fi
            local cfg
            for cfg in 1 2; do
                local envs="$first" tag="$lf" expect="$first_expect"
                [ "$cfg" = 2 ] && { envs="$second"; tag="$ls"; expect="$second_expect"; }
                # shellcheck disable=SC2086
                if ! env $envs LORR_CPUSET="$cpus" LORR_PAR_MEM="$PAR_MEM" \
                    LORR_RUN_DIR="$rundir" LORR_SKIP_POST=1 \
                    bash "$SCRIPT_DIR/bench.sh" "${BENCH_OPTS[@]}" \
                    --seed "$seed" --out-tag "$tag" --expect "$expect" $DIRTY_FLAG \
                    > "/tmp/ab_slot${slot}_s${seed}_${tag}.log" 2>&1; then
                    echo "SLOT $slot seed $seed arm $tag FAILED — tail:" >&2
                    tail -5 "/tmp/ab_slot${slot}_s${seed}_${tag}.log" >&2
                fi
            done
        done
    }
    collect_seed() {
        local seed="$1"
        local slot=$(( (seed - 1) % JOBS ))
        local rundir="$PROJECT_DIR/results/latest_slot${slot}"
        local tag ev expect out lg tasks
        for tag in A B; do
            ev="$ENV_A"; [ "$tag" = B ] && ev="$ENV_B"
            expect="$EXPECT_A"; [ "$tag" = B ] && expect="$EXPECT_B"
            out="$rundir/${PROBLEM}${SUFFIX}${seed}_${tag}.json"
            lg="$rundir/${PROBLEM}${SUFFIX}${seed}_${tag}.log"
            if ! python3 "$SCRIPT_DIR/verify_knobs.py" "$lg" "$ev"; then
                echo "FATAL: knob verification failed ($lg)" >&2
                exit 1
            fi
            if ! python3 "$SCRIPT_DIR/verify_knobs.py" --expect "$lg" "$expect"; then
                echo "FATAL: expect verification failed ($lg)" >&2
                exit 1
            fi
            tasks=$(python3 -c "import json,sys; print(json.load(open(sys.argv[1]))['numTaskFinished'])" "$out")
            echo "${seed},${tag},${tasks}" >> "$CSV"
            echo "    seed=$seed $tag tasks=$tasks"
        done
    }
    for slot in $(seq 0 $((JOBS - 1))); do slot_worker "$slot" & done
    wait
    for seed in $(seq 1 "$SEEDS"); do collect_seed "$seed"; done
    python3 "$SCRIPT_DIR/ab_stats.py" "$CSV"
    exit 0
fi

for seed in $(seq 1 "$SEEDS"); do
    echo "==> Seed $seed / $SEEDS"
    if [ $((seed % 2)) -eq 1 ]; then
        run_arm "$ENV_A" "$LABEL_A" "$seed" "$EXPECT_A"
        run_arm "$ENV_B" "$LABEL_B" "$seed" "$EXPECT_B"
    else
        run_arm "$ENV_B" "$LABEL_B" "$seed" "$EXPECT_B"
        run_arm "$ENV_A" "$LABEL_A" "$seed" "$EXPECT_A"
    fi
done

echo ""
echo "==> Paired statistics ($CSV)"
python3 "$SCRIPT_DIR/ab_stats.py" "$CSV"
