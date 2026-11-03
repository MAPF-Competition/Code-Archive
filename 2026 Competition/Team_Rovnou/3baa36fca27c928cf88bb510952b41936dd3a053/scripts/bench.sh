#!/usr/bin/env bash
# LORR26 benchmark runner.
#
# Measurement contract:
#   - Score runs execute ./build/lifelong, built via compile.sh — the exact
#     script and binary the evaluation server uses. Optimization level and
#     BUILD_TESTS therefore match the submission. The bench wrapper sets
#     LORR_PROF=1 by default for local KPI capture only; the submitted binary and
#     evaluation server remain inert because they never run through this wrapper.
#     Pass --no-profile (or PROFILE=0) for a child environment with no LORR_PROF.
#     GNU /usr/bin/time -v is used for resource stats when available; hosts with
#     a non-GNU time command still run the solver and simply omit .time stats.
#   - The tick-dump instrumented binary (RelWithDebInfo + ENABLE_TICK_DUMP)
#     is built and run ONLY with --tickdump; its numbers are for LiveViz
#     debugging and must never be compared against score runs.
#   - Provenance (git state, binary identity, time limits) is recorded in
#     summary.txt and meta.json. When .bench_provenance exists (written by
#     `make remote-push` with the LOCAL git state), it overrides the local
#     .git, which is stale on the remote because rsync excludes it.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
IMAGE_NAME="lorr26_base"
RESULTS_DIR="$PROJECT_DIR/results"
LATEST_DIR="$RESULTS_DIR/latest"
# LORR_RUN_DIR: per-slot output isolation for the parallel A/B harness
# (concurrent bench invocations must never share/rm each other's dir).
RUN_DIR="${LORR_RUN_DIR:-}"

SUITE="smoke"
SINGLE_PROBLEM=""
SIM_TICKS=""
COMPILE_ONLY=false
ALLOW_DIRTY=false
# Profiling (LORR_PROF) is ON by default for bench-only KPI capture. This is a
# wrapper child-env setting, not a compile flag, so score/evaluation runs that
# launch the binary directly never inherit it. Use --no-profile or PROFILE=0 for
# a production-inert child env. The /usr/bin/time wrapper stays on regardless.
PROFILE="${PROFILE:-true}"
PROGRESS="${PROGRESS:-auto}"
PROGRESS_INTERVAL="${PROGRESS_INTERVAL:-10}"
LOCAL=false
TICKDUMP=false
PARALLEL=false
SAVE_NAME=""
BASELINE=false
PREPROCESS_MS=""
PLAN_COMM_MS=""
SEED_LIST=""
NO_COMPILE=false
DELAY_PROFILE=""
OUT_TAG=""
EXPECT_CONTRACT=""
ALLOW_STALE=false

while [ $# -gt 0 ]; do
    case "$1" in
        --suite) SUITE="$2"; shift 2 ;;
        --problem)
            if [ $# -lt 2 ] || [[ "$2" == --* ]]; then
                echo "ERROR: missing value for --problem" >&2
                exit 1
            fi
            SINGLE_PROBLEM="$2"
            shift 2
            ;;
        --ticks) SIM_TICKS="$2"; shift 2 ;;
        --compile-only) COMPILE_ONLY=true; shift ;;
        --allow-dirty) ALLOW_DIRTY=true; shift ;;
        --profile) PROFILE=true; shift ;;
        --no-profile) PROFILE=false; shift ;;
        --progress) PROGRESS=1; shift ;;
        --no-progress) PROGRESS=0; shift ;;
        --local) LOCAL=true; shift ;;
        --tickdump) TICKDUMP=true; shift ;;
        --parallel) PARALLEL=true; shift ;;
        --save) SAVE_NAME="$2"; shift 2 ;;
        --baseline) BASELINE=true; shift ;;
        --preprocess-time) PREPROCESS_MS="$2"; shift 2 ;;
        --time-scale)
            echo "ERROR: --time-scale has been removed; use production-equivalent timing." >&2
            exit 1
            ;;
        --seeds) SEED_LIST="$(seq 1 "$2" | tr '\n' ' ')"; shift 2 ;;
        --seed) SEED_LIST="$2"; shift 2 ;;
        --no-compile) NO_COMPILE=true; shift ;;
        --delay-profile) DELAY_PROFILE="$2"; shift 2 ;;
        --out-tag) OUT_TAG="_$2"; shift 2 ;;
        --plan-comm) PLAN_COMM_MS="$2"; shift 2 ;;
        --expect) EXPECT_CONTRACT="$2"; shift 2 ;;
        --allow-stale) ALLOW_STALE=true; shift ;;
        --help)
            cat <<'EOF'
Usage: bench.sh [options]
  --suite smoke|quick|medium|full   Problem suite (default: smoke)
  --problem NAME                    Single problem (random|warehouse|city|game|maze|room|iron_harvest;
                                    aliases: rand|fulfill|bos|orz)
  --ticks N                         Override simulation ticks
  --compile-only                    Build only, no runs
  --allow-dirty                     Skip the dirty-tree check
  --profile                         Set LORR_PROF=1 in the child env.
  --no-profile                      Do not set LORR_PROF in the child env.
  --progress                        Print parent-side ETA from existing logs
  --no-progress                     Disable progress/ETA output
  --local                           Build/run on host instead of Docker
  --tickdump                        Build & run the instrumented tick-dump binary
                                    (LiveViz only — NOT comparable to score runs)
  --parallel                        Run suite problems concurrently
  --save NAME                       Also save the run as checkpoint NAME
  --baseline                        Also record the run as results/baseline
  --preprocess-time MS              Pass --preprocessTimeLimit MS to lifelong
                                    (evaluation server grants 1800000 = 30 min)

Production-equivalent timing:
  --time-scale S                    Removed. Timing compression is rejected;
                                    benchmark runs use production-equivalent
                                    timing unless --plan-comm is explicit.
  --seeds K                         Run delayConfig.seed = 1..K variants
  --seed N                          Run a single specific delay seed
  --delay-profile high              Official-range stress delays
                                    (pDelay=0.02, duration 50-200 ticks)
  --plan-comm MS                    Real-time tight-comm scenario: set
                                    planCommTimeLimit only (official range
                                    250-5000).
  --no-compile                      Skip the build step (A/B harness reuses
                                    one binary across env configurations)
  --expect 'k=v,...'                Require matching [Knobs] banner tokens
                                    after every run, or write .INVALID + fail.
  --allow-stale                     Skip enforced provenance/build-stamp checks.
EOF
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 1
            ;;
    esac
done

# Resolve profiling into the env prefix used by both run paths. This is only a
# wrapper child-env prefix; compile.sh / evaluation never set LORR_PROF.
PROF_ENV=""
case "$PROFILE" in
    1|on|true|yes|TRUE|True) PROFILE=true; PROF_ENV="env LORR_PROF=1" ;;
    *) PROFILE=false ;;
esac

# ---- Flag validation ----------------------------------------------------------
if [ -n "$DELAY_PROFILE" ] && [ "$DELAY_PROFILE" != "high" ]; then
    echo "ERROR: --delay-profile supports only: high" >&2
    exit 1
fi

# Effective per-episode planner budget, for provenance.
EFFECTIVE_PLAN_COMM="${PLAN_COMM_MS:-1000}"

# ---- Provenance -------------------------------------------------------------
# .bench_provenance (written by `make remote-push`) carries the LOCAL git state
# to the remote, whose own .git never advances (rsync excludes it). Local runs
# ignore stale provenance unless remote make targets opt in explicitly.
PROV_FILE="$PROJECT_DIR/.bench_provenance"
USING_PROVENANCE=false
if [ "${LORR_USE_PROVENANCE:-0}" = "1" ] && [ -f "$PROV_FILE" ]; then
    # shellcheck disable=SC1090
    . "$PROV_FILE"
    USING_PROVENANCE=true
fi

git_dirty_files() {
    git -C "$PROJECT_DIR" status --porcelain --untracked-files=normal 2>/dev/null \
        | grep -v '^?? results/' \
        | grep -v '^?? Dockerfile.base$' \
        | grep -v '^?? build/' \
        || true
}

GIT_HASH="${PROV_GIT_HASH:-$(git -C "$PROJECT_DIR" rev-parse --short HEAD 2>/dev/null || echo unknown)}"
GIT_HASH_FULL="${PROV_GIT_HASH_FULL:-$(git -C "$PROJECT_DIR" rev-parse HEAD 2>/dev/null || echo unknown)}"
GIT_BRANCH="${PROV_GIT_BRANCH:-$(git -C "$PROJECT_DIR" rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)}"
GIT_DIRTY="${PROV_GIT_DIRTY:-$([ -n "$(git_dirty_files)" ] && echo true || echo false)}"
BUILD_STAMP_UTC="$(date -u +%Y%m%dT%H%M%SZ 2>/dev/null || date +%Y%m%dT%H%M%SZ)"
export LORR_BUILD_STAMP="${LORR_BUILD_STAMP:-${GIT_HASH}-${BUILD_STAMP_UTC}}"

# Dirty-tree gate: with provenance the pushed local state is authoritative and
# the remote git status is meaningless, so the gate only applies without it.
if [ "$USING_PROVENANCE" != true ] && [ "$ALLOW_DIRTY" != true ]; then
    DIRTY_FILES="$(git_dirty_files)"
    if [ -n "$DIRTY_FILES" ]; then
        echo "ERROR: Uncommitted changes detected. Use --allow-dirty to override." >&2
        echo "$DIRTY_FILES" | head -20 >&2
        exit 1
    fi
fi

if [ "$TICKDUMP" = true ]; then
    BINARY_KIND="tickdump"
    BUILD_TYPE="RelWithDebInfo+ENABLE_TICK_DUMP"
    BINARY_PATH="./build-tickdump/lifelong"
else
    BINARY_KIND="release"
    BUILD_TYPE="Release(compile.sh)"
    BINARY_PATH="./build/lifelong"
fi

# Problems that exceed small-host memory (lazy tables + 10k-agent planner
# structures need tens of GB; only the 128GiB eval box fits them). Refuse
# on hosts under ~48GB unless BENCH_FORCE_BIG=1.
require_big_host() {
    if [ "${BENCH_FORCE_BIG:-0}" = "1" ]; then return 0; fi
    local kb
    kb=$(grep MemTotal /proc/meminfo 2>/dev/null | awk '{print $2}')
    [ -z "$kb" ] && kb=$(( $(sysctl -n hw.memsize 2>/dev/null || echo 0) / 1024 ))
    if [ "$kb" -lt 48000000 ]; then
        echo "ERROR: problem '$1' needs a >=48GB host (this one: $((kb/1024/1024))GB)." >&2
        echo "       It OOM-hung the bench host twice. Use iron-mini (2000 agents)" >&2
        echo "       for heuristic validation, or BENCH_FORCE_BIG=1 to override." >&2
        exit 1
    fi
}

get_input_file() {
    case "$1" in
        random|rand) echo "example_problems/random.domain/random-example_400.json" ;;
        warehouse|fulfill) echo "example_problems/warehouse.domain/fulfill-example_2500.json" ;;
        warehouse_moderate) echo "example_problems/warehouse.domain/fulfill-moderate_2500.json" ;;
        fulfill_proxy_5000) echo "example_problems/warehouse.domain/fulfill-proxy_5000.json" ;;
        fulfill_proxy_7500) echo "example_problems/warehouse.domain/fulfill-proxy_7500.json" ;;
        city|bos) echo "example_problems/city.domain/bos-example_600.json" ;;
        game|orz) echo "example_problems/game.domain/orz-example_1800.json" ;;
        # V5 G0-B: bootstrap-resampled from the official orz task pool, whole
        # pairs, with replacement. The only honest large-fleet game fixtures.
        # Built and checked by scripts/make_bootstrap_proxy.py; the caveat rides
        # in the files themselves. Distinct tasks are bounded by the source pool.
        orz_boot_3600) echo "example_problems/game.domain/orz-boot_3600.json" ;;
        orz_boot_5000) echo "example_problems/game.domain/orz-boot_5000.json" ;;
        orz_boot_6500) echo "example_problems/game.domain/orz-boot_6500.json" ;;
        # ARTIFACT -- FORBIDDEN FOR JUDGEMENT (V5 §1.1 C3). Both of these are the
        # official task file concatenated with itself: every real pair appears
        # exactly twice, so the second half of the episode replays the first
        # half's goals in order. Kept only so the runs already recorded against
        # them stay reproducible. Use orz_boot_* for any new K-ladder.
        orz_t2000|orz-t2000) echo "example_problems/game.domain/orz-t2000.json" ;;
        maze) echo "example_problems/maze.domain/maze-example_40.json" ;;
        room) echo "example_problems/room.domain/room-example_150.json" ;;
        iron_harvest) require_big_host iron_harvest; echo "example_problems/iron_harvest.domain/iron-example_10000.json" ;;
        iron_mini) echo "example_problems/iron_harvest.domain/iron-mini_2000.json" ;;
        iron_proxy_3000) echo "example_problems/iron_harvest.domain/iron-proxy_3000.json" ;;
        iron_proxy_4000) echo "example_problems/iron_harvest.domain/iron-proxy_4000.json" ;;
        iron_proxy_6000) echo "example_problems/iron_harvest.domain/iron-proxy_6000.json" ;;
        rand_proxy_800) echo "example_problems/random.domain/rand-proxy_800.json" ;;
        rand_proxy_1500) echo "example_problems/random.domain/rand-proxy_1500.json" ;;
        orz_proxy_3600) echo "example_problems/game.domain/orz-proxy_3600.json" ;;  # ARTIFACT, see above
        *) echo "" ;;
    esac
}

get_suite_config() {
    case "$1" in
        smoke)
            PROBLEMS="random"
            DEFAULT_TICKS=500
            ;;
        quick)
            PROBLEMS="random warehouse"
            DEFAULT_TICKS=3000
            ;;
        medium)
            PROBLEMS="random warehouse city game"
            DEFAULT_TICKS=2000
            ;;
        full)
            PROBLEMS="random warehouse city game maze room iron_harvest"
            DEFAULT_TICKS=5000
            ;;
        *)
            echo "Unknown suite: $1" >&2
            exit 1
            ;;
    esac
}

ensure_base_image() {
    if ! docker image inspect "$IMAGE_NAME" >/dev/null 2>&1; then
        bash "$SCRIPT_DIR/setup_docker.sh"
    fi
}

compute_jobs() {
    local ncpu
    ncpu=$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)
    local jobs=$(( ncpu / 2 ))
    if [ "$jobs" -lt 1 ]; then jobs=1; fi
    echo "$jobs"
}

has_gnu_time() {
    [ -x /usr/bin/time ] && /usr/bin/time -v -o /dev/null true >/dev/null 2>&1
}

make_run_uuid() {
    if command -v uuidgen >/dev/null 2>&1; then
        uuidgen | tr '[:upper:]' '[:lower:]'
    else
        printf '%s_%s\n' "$(date +%Y%m%d%H%M%S)" "$$"
    fi
}

compile_local() {
    (
        cd "$PROJECT_DIR"
        local cmake_extra=""
        if [ "$(uname)" = "Darwin" ]; then
            local boost_root
            boost_root=$(brew --prefix boost 2>/dev/null || true)
            if [ -n "$boost_root" ] && [ -d "$boost_root" ]; then
                cmake_extra="-DBOOST_ROOT=${boost_root} -DBoost_NO_WARN_NEW_VERSIONS=ON"
            fi
        else
            # Linux bare-host (no Docker): a pip/rye pybind11 is not on cmake's
            # default search path -- it only resolved inside the Docker image's
            # conda. Hint it explicitly so `--local` finds it; without this the
            # host build fails at find_package(pybind11). No-op if pybind11 is
            # absent or already on the path.
            local pb_dir
            pb_dir=$(python3 -m pybind11 --cmakedir 2>/dev/null || true)
            if [ -n "$pb_dir" ] && [ -d "$pb_dir" ]; then
                cmake_extra="-Dpybind11_DIR=${pb_dir}"
            fi
        fi
        if [ "$TICKDUMP" = true ]; then
            cmake -B build-tickdump ./ -DCMAKE_BUILD_TYPE=RelWithDebInfo \
                -DENABLE_TICK_DUMP=ON -DBUILD_TESTS=OFF $cmake_extra
            make -C build-tickdump lifelong -j"$(compute_jobs)"
        else
            mkdir -p build
            cmake -B build ./ -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF $cmake_extra
            make -C build lifelong -j"$(compute_jobs)"
        fi
    )
}

compile_docker() {
    ensure_base_image
    if [ "$TICKDUMP" = true ]; then
        local jobs
        jobs=$(compute_jobs)
        docker run --rm \
            -v "$PROJECT_DIR:/MAPF/codes" \
            -w /MAPF/codes \
            "$IMAGE_NAME" \
            bash -lc "mkdir -p build-tickdump && cmake -B build-tickdump ./ -DCMAKE_BUILD_TYPE=RelWithDebInfo -DENABLE_TICK_DUMP=ON -DBUILD_TESTS=OFF && make -C build-tickdump lifelong -j${jobs}"
    else
        # Score build: run the literal submission build script on a fresh CMake
        # cache, exactly as the evaluation server does on a clean clone.
        # No memory cap here — compile.sh uses unbounded -j.
        docker run --rm \
            -v "$PROJECT_DIR:/MAPF/codes" \
            -w /MAPF/codes \
            "$IMAGE_NAME" \
            bash -lc "rm -f build/CMakeCache.txt && bash ./compile.sh"
    fi
}

lifelong_args() {
    local input_file="$1" output_file="$2" ticks="$3"
    local args="--inputFile \"$input_file\" -o \"$output_file\" --simulationTime $ticks"
    if [ -n "$PREPROCESS_MS" ]; then
        args="$args --preprocessTimeLimit $PREPROCESS_MS"
    fi
    if [ -n "$PLAN_COMM_MS" ]; then
        args="$args -t $PLAN_COMM_MS"
    fi
    echo "$args"
}

parse_mem_mb() {
    local raw="$1"
    raw="${raw,,}"
    case "$raw" in
        *g) echo $(( ${raw%g} * 1024 )) ;;
        *m) echo "${raw%m}" ;;
        *k) echo $(( (${raw%k} + 1023) / 1024 )) ;;
        *[!0-9]*) echo "" ;;
        *) echo "$raw" ;;
    esac
}

docker_memory_for_problem() {
    local problem="$1"
    if [ -n "${LORR_PAR_MEM:-}" ]; then
        echo "$LORR_PAR_MEM"
        return
    fi
    case "$problem" in
        iron_harvest) echo "${LORR_IRON_MEM:-12g}" ;;
        warehouse) echo "${LORR_WAREHOUSE_MEM:-12g}" ;;
        fulfill_proxy_*) echo "${LORR_WAREHOUSE_MEM:-12g}" ;;
        *) echo "${LORR_DOCKER_MEM:-6g}" ;;
    esac
}

format_duration() {
    local seconds="$1"
    if [ "$seconds" -lt 0 ]; then
        echo "unknown"
        return
    fi
    printf "%dm%02ds" $((seconds / 60)) $((seconds % 60))
}

progress_enabled() {
    case "$PROGRESS" in
        1|on|true|yes|TRUE|True) ;;
        auto) [ -t 2 ] || return 1 ;;
        *) return 1 ;;
    esac
    [ "$PARALLEL" != true ] || return 1
    [ "${LORR_SKIP_POST:-0}" != "1" ] || return 1
    [ "${LORR_SKIP_PROGRESS:-0}" != "1" ] || return 1
    return 0
}

latest_progress_tick() {
    local log_file="$1"
    [ -f "$log_file" ] || { echo 0; return; }
    grep -Eo 'timetick=[0-9]+' "$log_file" 2>/dev/null \
        | tail -1 \
        | sed 's/.*=//' \
        || true
}

monitor_progress() {
    local run_pid="$1" problem="$2" ticks="$3" log_file="$4"
    local start now elapsed tick pct eta
    start=$(date +%s)
    echo "==> progress[$problem] target=${ticks}t" >&2
    while kill -0 "$run_pid" 2>/dev/null; do
        sleep "$PROGRESS_INTERVAL"
        now=$(date +%s)
        elapsed=$((now - start))
        tick="$(latest_progress_tick "$log_file")"
        [ -n "$tick" ] || tick=0
        if [ "$tick" -gt "$ticks" ]; then tick="$ticks"; fi
        if [ "$tick" -gt 0 ]; then
            pct=$((tick * 100 / ticks))
            eta=$((elapsed * (ticks - tick) / tick))
        else
            pct=0
            eta=-1
        fi
        echo "==> progress[$problem] tick=${tick}/${ticks} (${pct}%) elapsed=$(format_duration "$elapsed") eta=$(format_duration "$eta")" >&2
    done
}

run_with_progress() {
    local problem="$1" ticks="$2" log_file="$3"
    shift 3
    if ! progress_enabled; then
        "$@"
        return
    fi
    "$@" &
    local run_pid=$!
    monitor_progress "$run_pid" "$problem" "$ticks" "$log_file" &
    local monitor_pid=$!
    local exit_code
    set +e
    wait "$run_pid"
    exit_code=$?
    set -e
    kill "$monitor_pid" >/dev/null 2>&1 || true
    wait "$monitor_pid" 2>/dev/null || true
    return "$exit_code"
}

# ---- Seed / delay-profile variants -------------------------------------------
# Variants are written next to the base JSON (same directory keeps the
# relative mapFile/agentFile/taskFile paths valid) and removed on exit.
GENERATED_VARIANTS=()
cleanup_variants() {
    local f
    for f in ${GENERATED_VARIANTS[@]+"${GENERATED_VARIANTS[@]}"}; do
        rm -f "$PROJECT_DIR/$f"
    done
}
trap cleanup_variants EXIT

make_variant() {
    local input_file="$1" seed="$2"
    python3 - "$PROJECT_DIR" "$input_file" "$seed" "$DELAY_PROFILE" <<'PY'
import json, os, sys
root, rel, seed, profile = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
d = json.load(open(os.path.join(root, rel)))
dc = d.setdefault('delayConfig', {})
suffix = ''
if profile == 'high':
    # Official benchmark range extremes (leagueofrobotrunners.org/evaluation):
    # delay probability up to 0.02, delay magnitude up to 200 ticks.
    dc['pDelay'] = 0.02
    dc['minDelay'] = 50
    dc['maxDelay'] = 200
    suffix += '_dhigh'
if seed:
    dc['seed'] = int(seed)
    suffix += '_seed' + seed
base, ext = os.path.splitext(rel)
out_rel = base + suffix + ext
with open(os.path.join(root, out_rel), 'w') as f:
    json.dump(d, f, indent=2)
print(out_rel)
PY
}

run_problem_local() {
    local problem="$1" ticks="$2" input_file="$3" suffix="$4"
    local output_file="$RUN_DIR/${problem}${suffix}.json"
    local log_file="$RUN_DIR/${problem}${suffix}.log"
    local time_file="$RUN_DIR/${problem}${suffix}.time"
    # GNU time is OPTIONAL: fall back to a bare run when /usr/bin/time is absent
    # or non-GNU (macOS). analyze_run.py treats a missing .time file as zero
    # resource stats.
    local time_prefix=""
    has_gnu_time && time_prefix="/usr/bin/time -v -o \"$time_file\""
    local cmd="{ printf '[RUN_PROVENANCE] git_rev=%s dirty=%s\\n' '$GIT_HASH_FULL' '$GIT_DIRTY'; $time_prefix $PROF_ENV \"$BINARY_PATH\" $(lifelong_args "$input_file" "$output_file" "$ticks") ${LORR_FSP:+--fileStoragePath \"$LORR_FSP\"}; } > \"$log_file\" 2>&1"
    run_with_progress "$problem" "$ticks" "$log_file" bash -lc "$cmd"
}

# Refuse to launch when the host is already memory-tight: a swapping host
# starves sshd/cloudflared and looks like a dead server from outside
# (cause of repeated 2026-06-10/11 outages). Containers run with
# memory-swap == memory so overruns OOM the container, never the host.
preflight_memory() {
    local required_mem="${1:-}"
    local avail_kb
    avail_kb=$(grep MemAvailable /proc/meminfo 2>/dev/null | awk '{print $2}')
    [ -z "$avail_kb" ] && return 0  # non-Linux host (mac local runs)
    local avail_mb=$((avail_kb / 1024))
    if [ -n "$required_mem" ]; then
        local required_mb
        required_mb="$(parse_mem_mb "$required_mem")"
        if [ -n "$required_mb" ] && [ "$avail_mb" -lt "$required_mb" ]; then
            echo "ERROR: Docker memory cap $required_mem needs ${required_mb}MB available (this host: ${avail_mb}MB)." >&2
            echo "       Lower LORR_*_MEM, free memory, or run on a larger host." >&2
            exit 1
        fi
    fi
    if [ "$avail_kb" -lt 3000000 ]; then
        echo "ERROR: only ${avail_mb}MB available on host — refusing to start" >&2
        exit 1
    fi
}

run_problem_docker() {
    local problem="$1" ticks="$2" input_file="$3" suffix="$4"
    local rel_dir="results/$(basename "$RUN_DIR")"
    local output_file="$rel_dir/${problem}${suffix}.json"
    local log_file="$rel_dir/${problem}${suffix}.log"
    local mem
    mem="$(docker_memory_for_problem "$problem")"
    preflight_memory "$mem"
    # Shipped-artifact support: LORR_FSP on the host names a directory of
    # distance artifacts; it mounts read-only and lifelong gets
    # --fileStoragePath (mirrors the eval server's Large File Storage).
    local fsp_args=() fsp_flag=""
    if [ -n "${LORR_FSP:-}" ] && [ -d "${LORR_FSP}" ]; then
        fsp_args=(-v "${LORR_FSP}:/artifacts:ro")
        fsp_flag="--fileStoragePath /artifacts"
    fi
    local cpuset_args=()
    if [ -n "${LORR_CPUSET:-}" ]; then
        cpuset_args=(--cpuset-cpus "$LORR_CPUSET")
    fi
    local host_log_file="$PROJECT_DIR/$log_file"
    echo "==> docker[$problem] memory=$mem" >&2
    run_with_progress "$problem" "$ticks" "$host_log_file" docker run --rm \
        "${fsp_args[@]}" \
        "${cpuset_args[@]}" \
        --memory="$mem" --memory-swap="$mem" \
        -e LORR_SCHEDULER \
        -e LORR_WAREHOUSE_CUSTOM \
        -e LORR_REASSIGN \
        -e LORR_WARMUP_MB \
        -e LORR_DELAY_AWARE \
        -e LORR_EXEC_BYPASS \
        -e LORR_BTPG_SWITCH \
        -e LORR_ROVNOU \
        -e LORR_ROVNOU_MODE \
        -e LORR_ROVNOU_SLOW \
        -e LORR_ROVNOU_MID \
        -e LORR_ROVNOU_FAST \
        -e LORR_ROVNOU_EXEC \
        -e LORR_ROVNOU_WINDOW \
        -e LORR_ROVNOU_KSTAR_INIT \
        -e LORR_ROVNOU_PUSH_BOUND \
        -e LORR_ROVNOU_STAGED_DEPTH \
        -e LORR_ROVNOU_BURST_THREADS \
        -e LORR_ROVNOU_ORI_H \
        -e LORR_ROVNOU_PATH_SCORE \
        -e LORR_ATLAS_TAX \
        -e LORR_ATLAS_TAX_EVERY \
        -e LORR_CONTROLLER \
        -e LORR_ATLAS_AGENT_SIZE \
        -e LORR_ATLAS_CAND_CAP \
        -e LORR_ATLAS_REPAIR \
        -e LORR_ATLAS_REROUTE \
        -e LORR_ATLAS_HORIZON \
        -e LORR_ATLAS_STALL_RELEASE \
        -e LORR_ATLAS_SHADOW \
        -e LORR_ATLAS_FILL_ONLY \
        -e LORR_ATLAS_TRACE \
        -e LORR_ATLAS_TRACE_SAMPLE \
        -e LORR_ROVNOU_DEADLINE \
        -e LORR_ROVNOU_DEADLINE_UNITS_PER_MS \
        -e LORR_ROVNOU_FLOW_THREADS \
        -e LORR_ROVNOU_FLOW_BATCH \
        -e LORR_ROVNOU_TRACE_AGENTS \
        -e LORR_ROVNOU_TRACE_TICKS \
        -e LORR_ROVNOU_TRACE_OUT \
        -e LORR_ROVNOU_TRACE_MAX_MB \
        -e LORR_ROVNOU_RECORD \
        -e LORR_ROVNOU_FLOW \
        -e LORR_ROVNOU_FLOW_LAMBDA \
        -e LORR_ROVNOU_FLOW_ITERS \
        -e LORR_ROVNOU_FLOW_PERIOD \
        -e LORR_ROVNOU_LANES \
        -e LORR_ROVNOU_LANES_PENALTY \
        -e LORR_ROVNOU_DISPATCH \
        -e LORR_ROVNOU_AUDIT \
        -e LORR_ROVNOU_EXEC_COMPAT \
        -e LORR_ROVNOU_ROT_COMMIT \
        -e LORR_ROVNOU_HEAT \
        -e LORR_ROVNOU_GUIDE \
        -e LORR_ROVNOU_GUIDE_COMMIT \
        -e LORR_ROVNOU_GUIDE_FOLLOW \
        -e LORR_ROVNOU_GUIDE_BUDGET \
        -e LORR_ROVNOU_GUIDE_LOOKAHEAD \
        -e LORR_ROVNOU_GUIDE_WINDOW \
        -e LORR_ROVNOU_HEAD_ONLY \
        -e LORR_ROVNOU_TURN_COST \
        -e LORR_STAGE_TRACE \
        -e LORR_ROVNOU_PORTAL \
        -e LORR_ROVNOU_PORTAL_TILE \
        -e LORR_ROVNOU_PORTAL_PRICE \
        -e LORR_ROVNOU_PORTAL_PRICE_LAMBDA \
        -e LORR_ROVNOU_PORTAL_PRICE_MAX \
        -e LORR_ROVNOU_PORTAL_PRICE_PERIOD \
        -e LORR_ROVNOU_PORTAL_PRICE_ALPHA \
        -e LORR_ROVNOU_REGION \
        -e LORR_ROVNOU_REGION_TILE \
        -e LORR_ROVNOU_REGION_LAMBDA \
        -e LORR_ROVNOU_REGION_CONTRA \
        -e LORR_ROVNOU_REGION_ALPHA \
        -e LORR_FROZEN_SCHED \
        -e LORR_PLANNER_DELAY \
        -e LORR_ROT_RANK \
        -e LORR_TURN_W \
        -e LORR_ROT_W \
        -e LORR_FW_CAP \
        -e LORR_FW \
        -e LORR_FW_PASSES \
        -e LORR_FW_MS \
        -e LORR_FW_REPLAN_CAP \
        -e LORR_FW_REALLOC \
        -e LORR_FW_NOPRICE \
        -e LORR_TRACE_AGENTS \
        -e LORR_TRACE_TICKS \
        -e LORR_TRACE_OUT \
        -e LORR_TRACE_CTX_R \
        -e LORR_TRACE_LEDGER \
        -e LORR_ROUTE_EFF \
        -e LORR_ERRAND_LOOKTHROUGH \
        -e LORR_FLOWSUM \
        -e LORR_FLOWSUM_TOPK \
        -e LORR_FW_JACOBI \
        -e LORR_FW_JACOBI_T \
        -e LORR_FW_JACOBI_BATCH \
        -e LORR_FW_MULTISTART \
        -e LORR_FW_MULTISTART_N \
        -e LORR_RESCUE \
        -e LORR_RESCUE_BUDGET \
        -e LORR_RESCUE_MAXN \
        -e LORR_RESCUE_MIN \
        -e LORR_RESCUE_WINDOW \
        -e LORR_GUIDE_TRANSFER \
        -e LORR_HIER \
        -e LORR_JUNC_RESERVE \
        -e LORR_JUNC_HORIZON \
        -e LORR_DOOR_DETOUR \
        -e LORR_DOOR_DETOUR_W \
        -e LORR_ORACLE \
        -e LORR_H0 \
        -e LORR_ALT \
        -e LORR_ALT_K \
        -e LORR_ALT_SEL \
        -e LORR_ALT_SUBSET \
        -e LORR_DIST_MB \
        -e LORR_ORIENT \
        -e LORR_ORIENT_MB \
        -e LORR_PHI \
        -e LORR_PIBT_REGRET \
        -e LORR_ALLPAIRS \
        -e LORR_BTPG_V2 \
        -e LORR_PIBT_MAX_DEPTH \
        -e LORR_PIBT_MAX_WORK \
        -e LORR_PIBT_REGRET_W \
        -e LORR_PIBT_REGRET_SCALE \
        -e LORR_PHI_KEY \
        -e LORR_PHI_W \
        -e LORR_PHI_M \
        -e LORR_PHI_H \
        -e LORR_PHI_FROZEN \
        -e LORR_EPIBT_TIEROT \
        -e LORR_EPIBT_OPSA \
        -e LORR_EPIBT_OPSA_TPUT \
        -e LORR_EPIBT_OPSA_FLIPS \
        -e LORR_OPGEN_DUMP \
        -e LORR_OPGEN_SCORE_LOG \
        -e LORR_OPGEN_VAR \
        -e LORR_OPGEN_SHADOW \
        -e LORR_OPGEN_MARGIN \
        -e LORR_GUIDE \
        -e LORR_GUIDE_P \
        -e LORR_GUIDE_PAR \
        -e LORR_GUIDE_PAR_T \
        -e LORR_GUIDE_PAR_BATCH \
        -e LORR_GUIDE_MS \
        -e LORR_GUIDE_SHARE \
        -e LORR_GUIDE_ADMIT \
        -e LORR_GUIDE_ADMIT_FILL \
        -e LORR_GOAL_BFS \
        -e LORR_GOAL_BFS_PREFETCH \
        -e LORR_GOAL_BFS_PREFETCH_THREADS \
        -e LORR_PROG_LOG \
        -e LORR_SKIP_IDLE_GUIDE \
        -e LORR_STALE_GUIDE_BYPASS \
        -e LORR_ANTI_OSC \
        -e LORR_PLANNER \
        -e LORR_EXEC \
        -e LORR_EPIBT \
        -e LORR_EPIBT_SA \
        -e LORR_EPIBT_COMMIT1 \
        -e LORR_EPIBT_FLOW_OP \
        -e LORR_EPIBT_STRAIGHT_OP \
        -e LORR_CAP \
        -e LORR_EPIBT_AGE \
        -e LORR_EPIBT_RACE \
        -e LORR_EPIBT_RACE_K \
        -e LORR_RACE_MEM_LOG \
        -e LORR_EPIBT_DR \
        -e LORR_EPIBT_JAM \
        -e LORR_LANES \
        -e LORR_LANES_PENALTY \
        -e LORR_LTM \
        -e LORR_LTM_PMAX \
        -e LORR_LTM_DECAY \
        -e LORR_OCC \
        -e LORR_OCC_SCALE \
        -e LORR_OCC_SAMPLES \
        -e LORR_RESTARTS \
        -e LORR_RACE_TPUT \
        -e LORR_RACE_SCORE \
        -e LORR_RACE_WRITEBACK \
        -e LORR_ACCEPT_LOG \
        -e LORR_TPUT_DIVERGE \
        -e LORR_BASE_DIVERSITY \
        -e LORR_BASE_RESTART \
        -e LORR_RESTARTS_PAR \
        -e LORR_RESTARTS_THREADS \
        -e LORR_RESTARTS_K \
        -e LORR_REFINE \
        -e LORR_REFINE_K \
        -e LORR_REFINE_PAR \
        -e LORR_REFINE_THREADS \
        -e LORR_REFINE_NBR \
        -e LORR_ANNEAL_EXEC \
        -e LORR_ANNEAL_ITERS \
        -e LORR_ANNEAL_EVAL_HORIZON \
        -e LORR_ANNEAL_ADMISSION \
        -e LORR_A0_PROBE \
        -e LORR_PORTAL_RESEED \
        -e LORR_ANNEAL_REPLAY_DELAY_P \
        -e LORR_ANNEAL_REPLAY_INFLIGHT \
        -e LORR_DYN_FLEET \
        -e LORR_DYN_FLEET_ALPHA \
        -e LORR_SA \
        -e LORR_CONG \
        -e LORR_CONG_W \
        -e LORR_TRAFFIC \
        -e LORR_TRAFFIC_WS \
        -e LORR_TRAFFIC_WE \
        -e LORR_GLOBAL_ASSIGN \
        -e LORR_SCHED_ORIENT \
        -e LORR_IDLE_DWELL \
        -e LORR_IDLE_DWELL_CLEAR \
        -e LORR_IDLE_DWELL_RADIUS \
        -e LORR_METER \
        -e LORR_METER_BLOCK \
        -e LORR_METER_CAP \
        -e LORR_METER_FOCUS \
        -e LORR_METER_RADIUS \
        -e LORR_METER_HI \
        -e LORR_METER_LO \
        -e LORR_METER_MAXHOLD \
        -e LORR_METER_RELEASE \
        -e LORR_COST_SHAPE \
        -e LORR_COST_K \
        -e LORR_SCHED_CONG \
        -e LORR_SCHED_CONG_W \
        -e LORR_NARROW_PENALTY \
        -e LORR_EARLY_FINISH \
        -e LORR_EARLY_FINISH_D \
        -e LORR_TASK_AGE \
        -e LORR_TASK_AGE_W \
        -e LORR_DOOR_WAIT \
        -e LORR_DOOR_WAIT_W \
        -e LORR_DOOR_ROT \
        -e LORR_DOOR_ROT_W \
        -e LORR_DOOR_ROT_SCOPE \
        -e LORR_ZONE \
        -e LORR_ZONE_LAMBDA \
        -e LORR_PERCELL_CAP \
        -e LORR_MINCOST_FLOW \
        -e LORR_STEAL_ALL \
        -e LORR_GPU_DIST \
        -e LORR_LNS \
        -e LORR_LNS_PUSHINT \
        -e LORR_LNS_PRIO \
        -e LORR_WLNS \
        -e LORR_WLNS_WINDOW \
        -e LORR_WLNS_LOG \
        -e LORR_WLNS_MW \
        -e LORR_WLNS_MW_PENALTY \
        -e LORR_WLNS_MW_EDGE \
        -e LORR_WLNS_WARM_PCT \
        -e LORR_WLNS_HEUR \
        -e LORR_WLNS_INIT \
        -e LORR_WLNS_EPIBT_MS \
        -e LORR_WLNS_BUDGET_MS \
        -e LORR_WLNS_EMIT \
        -e LORR_WLNS_CONG \
        -e LORR_WLNS_CONG_BETA \
        -e LORR_WLNS_FLOWCAP \
        -e LORR_WLNS_TOL_MS \
        -e LORR_WLNS_VALIDSEED \
        -e LORR_WLNS_LACAM \
        -e LORR_LACAM_FWD \
        -e LORR_WLNS_LACAM_EXP \
        -e LORR_WLNS_LACAM_FAST \
        -e LORR_WLNS_LACAM_FLOOR_MS \
        -e LORR_WLNS_REPAIR \
        -e LORR_WLNS_SA \
        -e LORR_WLNS_SA_T0 \
        -e LORR_PLNS \
        -e LORR_ASYNC \
        -e LORR_PLNS_THREADS \
        -e LORR_PLNS_COOP \
        -e LORR_PLNS_COOP_SYNC_MS \
        -e LORR_WLNS_W_FILE \
        -e LORR_WLNS_REUSE \
        -e LORR_WLNS_USAGE_FILE \
        -e LORR_GG_USAGE_FILE \
        -e LORR_PRACE \
        -e LORR_PRACE_LOG \
        -e LORR_SCHED_LOG \
        -e LORR_GUIDE_LOG \
        -e LORR_STALL_WIN \
        -e LORR_DEPSTOP_WIN \
        -v "$PROJECT_DIR:/MAPF/codes" \
        -w /MAPF/codes \
        "$IMAGE_NAME" \
        bash -lc "mkdir -p ./$rel_dir && has_gnu_time() { [ -x /usr/bin/time ] && /usr/bin/time -v -o /dev/null true >/dev/null 2>&1; }; TP=''; has_gnu_time && TP='/usr/bin/time -v -o ${log_file%.log}.time'; { printf '[RUN_PROVENANCE] git_rev=%s dirty=%s\\n' '$GIT_HASH_FULL' '$GIT_DIRTY'; \$TP $PROF_ENV $BINARY_PATH $(lifelong_args "$input_file" "$output_file" "$ticks") $fsp_flag; } > \"$log_file\" 2>&1"
}

run_problem() {
    if [ "$LOCAL" = true ]; then
        run_problem_local "$1" "$2" "$3" "$4"
    else
        run_problem_docker "$1" "$2" "$3" "$4"
    fi
}

file_mtime_epoch() {
    local path="$1"
    stat -c %Y "$path" 2>/dev/null || stat -f %m "$path" 2>/dev/null
}

artifact_dir_for_current_run() {
    if [ "$LOCAL" = true ]; then
        echo "$RUN_DIR"
    else
        echo "$PROJECT_DIR/results/$(basename "$RUN_DIR")"
    fi
}

mark_invalid_result() {
    local output_file="$1" reason="$2"
    local marker="${output_file}.INVALID"
    mkdir -p "$(dirname "$marker")"
    {
        echo "invalid=1"
        echo "reason=$reason"
        echo "timestamp=$(date -u +%Y%m%dT%H%M%SZ 2>/dev/null || date +%Y%m%dT%H%M%SZ)"
    } > "$marker"
}

validate_new_file() {
    local path="$1" run_start="$2" output_file="$3"
    if [ ! -f "$path" ]; then
        mark_invalid_result "$output_file" "missing $(basename "$path")"
        echo "ERROR: expected run artifact missing: $path" >&2
        return 1
    fi
    local mtime
    mtime="$(file_mtime_epoch "$path")"
    if [ -z "$mtime" ] || [ "$mtime" -lt "$run_start" ]; then
        mark_invalid_result "$output_file" "stale $(basename "$path")"
        echo "ERROR: stale run artifact: $path" >&2
        return 1
    fi
}

validate_run_artifacts() {
    local problem="$1" suffix="$2" run_start="$3"
    local artifact_dir output_file log_file
    artifact_dir="$(artifact_dir_for_current_run)"
    output_file="$artifact_dir/${problem}${suffix}.json"
    log_file="$artifact_dir/${problem}${suffix}.log"

    validate_new_file "$log_file" "$run_start" "$output_file"
    validate_new_file "$output_file" "$run_start" "$output_file"

    if [ -n "$EXPECT_CONTRACT" ]; then
        if ! python3 "$SCRIPT_DIR/verify_knobs.py" --expect \
            "$log_file" "$EXPECT_CONTRACT"; then
            mark_invalid_result "$output_file" "expect mismatch: $EXPECT_CONTRACT"
            return 1
        fi
    fi

    if [ "$ALLOW_STALE" = true ]; then
        return 0
    fi
    if [ "$USING_PROVENANCE" = true ]; then
        if [ "$GIT_HASH" = unknown ]; then
            mark_invalid_result "$output_file" "missing provenance git hash"
            echo "ERROR: provenance hash is unknown; use --allow-stale to override" >&2
            return 1
        fi
        if ! python3 "$SCRIPT_DIR/verify_knobs.py" --build-stamp \
            "$log_file" "$GIT_HASH"; then
            mark_invalid_result "$output_file" "build stamp mismatch: $GIT_HASH"
            return 1
        fi
    else
        if ! python3 "$SCRIPT_DIR/verify_knobs.py" --build-stamp \
            "$log_file" "$GIT_HASH" >/dev/null 2>&1; then
            echo "WARNING: build stamp not enforced without .bench_provenance" >&2
        fi
    fi
}

run_problem_checked() {
    local problem="$1" ticks="$2" input_file="$3" suffix="$4"
    local run_start run_status artifact_dir output_file
    run_start="$(date +%s)"
    set +e
    run_problem "$problem" "$ticks" "$input_file" "$suffix"
    run_status=$?
    set -e
    if ! validate_run_artifacts "$problem" "$suffix" "$run_start"; then
        return 1
    fi
    if [ "$run_status" -ne 0 ]; then
        artifact_dir="$(artifact_dir_for_current_run)"
        output_file="$artifact_dir/${problem}${suffix}.json"
        mark_invalid_result "$output_file" "solver exit $run_status"
        return "$run_status"
    fi
}

# Runs one problem across the requested seed/profile variants (or the plain
# base instance when neither is set).
run_problem_all_seeds() {
    local problem="$1" ticks="$2"
    local base_input
    base_input="$(get_input_file "$problem")"
    if [ -z "$base_input" ]; then
        echo "ERROR: unknown problem '$problem'" >&2
        return 1
    fi
    if [ -z "$SEED_LIST" ] && [ -z "$DELAY_PROFILE" ]; then
        run_problem_checked "$problem" "$ticks" "$base_input" ""
        return
    fi
    if [ -z "$SEED_LIST" ]; then
        local v
        v="$(make_variant "$base_input" "")"
        GENERATED_VARIANTS+=("$v")
        run_problem_checked "$problem" "$ticks" "$v" "_dhigh"
        return
    fi
    local s v suffix
    for s in $SEED_LIST; do
        v="$(make_variant "$base_input" "$s")"
        GENERATED_VARIANTS+=("$v")
        suffix="_s${s}${OUT_TAG}"
        if [ "$DELAY_PROFILE" = "high" ]; then suffix="_dhigh_s${s}${OUT_TAG}"; fi
        run_problem_checked "$problem" "$ticks" "$v" "$suffix"
    done
}

if [ -n "$SINGLE_PROBLEM" ]; then
    PROBLEMS="$SINGLE_PROBLEM"
    TICKS="${SIM_TICKS:-3000}"
else
    get_suite_config "$SUITE"
    TICKS="${SIM_TICKS:-$DEFAULT_TICKS}"
fi

mkdir -p "$RESULTS_DIR"

if [ "$NO_COMPILE" = true ]; then
    : # A/B harness: one binary, env-only configuration changes.
elif [ "$LOCAL" = true ]; then
    compile_local
else
    compile_docker
fi

if [ "$COMPILE_ONLY" = true ]; then
    echo "Compile-only mode completed."
    exit 0
fi

if [ "$LOCAL" = true ] && [ ! -x "$PROJECT_DIR/${BINARY_PATH#./}" ]; then
    echo "ERROR: $BINARY_PATH not found after build" >&2
    exit 1
fi

# Normal runs write directly to the canonical per-run archive directory; latest
# is updated only after post-processing. Slot dirs (LORR_RUN_DIR set) still
# accumulate BOTH arms of a seed for the A/B harness and are archived afterward.
_TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
_RUN_UUID="${LORR_RUN_UUID:-$(make_run_uuid)}"
if [ "$GIT_DIRTY" = "true" ]; then
    _ARCHIVE_ID="dirty_${GIT_HASH}_${_TIMESTAMP}_${_RUN_UUID}"
else
    _ARCHIVE_ID="${GIT_HASH}_${_TIMESTAMP}_${_RUN_UUID}"
fi
if [ "$TICKDUMP" = true ]; then
    _ARCHIVE_ID="tickdump_${_ARCHIVE_ID}"
fi
_ARCHIVE_DIR="$RESULTS_DIR/runs/$_ARCHIVE_ID"
if [ -z "${LORR_RUN_DIR:-}" ]; then
    RUN_DIR="$_ARCHIVE_DIR"
    rm -rf "$RUN_DIR"
fi
mkdir -p "$RUN_DIR"

SUMMARY_FILE="$RUN_DIR/summary.txt"
{
    echo "suite=$SUITE"
    echo "ticks=$TICKS"
    echo "problems=$PROBLEMS"
    echo "timestamp=$_TIMESTAMP"
    echo "run_id=$_ARCHIVE_ID"
    echo "run_uuid=$_RUN_UUID"
    echo "source_run_dir=$RUN_DIR"
    echo "latest_dir=$LATEST_DIR"
    echo "git_hash=$GIT_HASH"
    echo "git_hash_full=$GIT_HASH_FULL"
    echo "branch=$GIT_BRANCH"
    echo "dirty=$GIT_DIRTY"
    echo "binary=$BINARY_KIND"
    echo "build_type=$BUILD_TYPE"
    echo "preprocess_ms=${PREPROCESS_MS:-30000}"
    echo "plan_comm_ms=$EFFECTIVE_PLAN_COMM"
    echo "profile=$PROFILE"
    echo "time_scale=1"
    echo "seeds=${SEED_LIST:-default}"
    echo "delay_profile=${DELAY_PROFILE:-standard}"
    echo "parallel=$PARALLEL"
    echo "expect=${EXPECT_CONTRACT:-none}"
    echo "allow_stale=$ALLOW_STALE"
    echo "build_stamp=$LORR_BUILD_STAMP"
    echo "docker_image=$([ "$LOCAL" = true ] && echo none || echo "$IMAGE_NAME")"
    echo "hostname=$(hostname)"
} > "$SUMMARY_FILE"

if [ "$TICKDUMP" = true ]; then
    echo "NOTE: tick-dump run — numbers are NOT comparable to score runs." >&2
fi

if [ "$PARALLEL" = true ]; then
    declare -a _pids=()
    declare -a _names=()
    for problem in $PROBLEMS; do
        run_problem_all_seeds "$problem" "$TICKS" &
        _pids+=("$!")
        _names+=("$problem")
    done
    FAILED=""
    for i in "${!_pids[@]}"; do
        if wait "${_pids[$i]}"; then
            echo "completed=${_names[$i]}" >> "$SUMMARY_FILE"
        else
            FAILED="$FAILED ${_names[$i]}"
        fi
    done
    if [ -n "$FAILED" ]; then
        echo "WARNING: failed problems:$FAILED" >&2
        echo "failed=$FAILED" >> "$SUMMARY_FILE"
    fi
else
    for problem in $PROBLEMS; do
        run_problem_all_seeds "$problem" "$TICKS"
        echo "completed=$problem" >> "$SUMMARY_FILE"
    done
fi

# ---- Archive run to results/runs/ for dashboard history ----
mkdir -p "$_ARCHIVE_DIR"
if [ "$RUN_DIR" != "$_ARCHIVE_DIR" ]; then
    cp "$RUN_DIR"/* "$_ARCHIVE_DIR/" 2>/dev/null
fi

# Generate meta.json for LiveViz dashboard / DuckDB import
python3 - "$_ARCHIVE_DIR" <<PYEOF
import json, os, glob, socket, sys
run_dir = sys.argv[1]
problems = []
for f in sorted(glob.glob(os.path.join(run_dir, '*.json'))):
    bn = os.path.basename(f)
    if bn in ('meta.json', 'analysis.json'): continue
    try:
        d = json.load(open(f))
        problems.append({'name': bn.replace('.json',''), 'tasks': d.get('numTaskFinished',0)})
    except Exception: pass
meta = {
    'run_id': '$_ARCHIVE_ID',
    'timestamp': '$_TIMESTAMP',
    'git_hash': '$GIT_HASH_FULL',
    'git_hash_short': '$GIT_HASH',
    'git_branch': '$GIT_BRANCH',
    'git_dirty': '$GIT_DIRTY' == 'true',
    'suite': '$SUITE',
    'sim_ticks': $TICKS,
    'binary': '$BINARY_KIND',
    'build_type': '$BUILD_TYPE',
    'preprocess_ms': int('${PREPROCESS_MS:-30000}'),
    'plan_comm_ms': $EFFECTIVE_PLAN_COMM,
    'profile': '$PROFILE' == 'true',
    'time_scale': 1,
    'run_uuid': '$_RUN_UUID',
    'source_run_dir': '$RUN_DIR',
    'latest_dir': '$LATEST_DIR',
    'seeds': '${SEED_LIST:-default}',
    'delay_profile': '${DELAY_PROFILE:-standard}',
    'docker_image': '$([ "$LOCAL" = true ] && echo none || echo "$IMAGE_NAME")',
    'hostname': socket.gethostname(),
    'problems': problems,
}
json.dump(meta, open(os.path.join(run_dir, 'meta.json'), 'w'), indent=2)
total = sum(p['tasks'] for p in problems)
print(f"total_tasks={total}")
PYEOF

_TOTAL_TASKS=$(python3 -c "
import json, os
m = json.load(open(os.path.join('$_ARCHIVE_DIR', 'meta.json')))
print(sum(p['tasks'] for p in m['problems']))
" 2>/dev/null || echo "?")

# ---- History CSV (consumed by checkpoint.sh history) ----
HISTORY_FILE="$RESULTS_DIR/history.csv"
if [ ! -f "$HISTORY_FILE" ]; then
    echo "timestamp,run_id,git_hash,binary,suite,ticks,total_tasks" > "$HISTORY_FILE"
fi
echo "${_TIMESTAMP},${_ARCHIVE_ID},${GIT_HASH},${BINARY_KIND},${SUITE},${TICKS},${_TOTAL_TASKS}" >> "$HISTORY_FILE"

# ---- Optional checkpoint / baseline copies ----
if [ -n "$SAVE_NAME" ]; then
    _CKPT_DIR="$RESULTS_DIR/checkpoints/$SAVE_NAME"
    rm -rf "$_CKPT_DIR"
    mkdir -p "$_CKPT_DIR"
    cp "$_ARCHIVE_DIR"/* "$_CKPT_DIR/"
    echo "Checkpoint saved to $_CKPT_DIR"
fi

if [ "$BASELINE" = true ]; then
    if [ "$TICKDUMP" = true ]; then
        echo "ERROR: refusing to record a tick-dump run as baseline." >&2
        exit 1
    fi
    rm -rf "$RESULTS_DIR/baseline"
    mkdir -p "$RESULTS_DIR/baseline"
    cp "$_ARCHIVE_DIR"/* "$RESULTS_DIR/baseline/"
    echo "Baseline recorded at $RESULTS_DIR/baseline"
fi

# Post-run KPI analysis (skipped per-slot in the parallel harness; the
# suite runs it once at the end)
if [ "${LORR_SKIP_POST:-0}" != "1" ]; then
    python3 "$SCRIPT_DIR/analyze_run.py" "$_ARCHIVE_DIR" --baseline "$RESULTS_DIR/baseline" 2>/dev/null || \
        python3 "$SCRIPT_DIR/analyze_run.py" "$_ARCHIVE_DIR" 2>/dev/null || \
        echo "WARNING: analyze_run.py failed" >&2
fi

# Import to DuckDB (single-writer: parallel slots defer to the suite end)
if [ "${LORR_SKIP_POST:-0}" != "1" ]; then
    python3 "$SCRIPT_DIR/import_to_duckdb.py" --run-dir "$_ARCHIVE_DIR" || \
        echo "WARNING: import_to_duckdb.py failed" >&2
fi

if [ -z "${LORR_RUN_DIR:-}" ]; then
    rm -rf "$LATEST_DIR"
    mkdir -p "$LATEST_DIR"
    cp "$_ARCHIVE_DIR"/* "$LATEST_DIR/"
    echo "Latest mirror written to $LATEST_DIR"
fi

echo "Archived to $_ARCHIVE_DIR"
echo "Results written to $_ARCHIVE_DIR"
