#!/usr/bin/env bash
# Sweep LORR_CAP on the full 10k-agent iron_harvest instance.
#
# This is an experiment harness only: it reuses bench.sh for all build/run
# mechanics so Docker passthrough, provenance, timing, and output layout stay in
# one place.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

CAPS="${IRON_CAPS:-600 800 1000 1200 1600 2000 2400 3200}"
TICKS="${TICKS:-3000}"
SEEDS="${SEEDS:-1}"
RUN_NAME="${RUN_NAME:-iron_cap_sweep_$(date +%Y%m%d_%H%M%S)}"
OVERWRITE=false
DRY_RUN=false
SELF_TEST=false
NO_COMPILE=false
LOCAL_FLAG=""
DELAY_PROFILE=""
PLAN_COMM=""
PROBLEM="${PROBLEM:-iron_harvest}"
TICKDUMP_FLAG=""

usage() {
    cat <<'EOF'
Usage: iron_cap_sweep.sh [options]
  --caps "800 1200 ..."  Space-separated LORR_CAP values (0 = uncapped)
  --ticks N              Simulation ticks per cap/seed (default: 3000)
  --seeds N              Run delayConfig.seed 1..N per cap (default: 1)
  --run-name NAME        results/NAME output directory
  --overwrite            Remove results/NAME before starting
  --no-compile           Reuse existing build/lifelong
  --local                Run on host instead of Docker
  --delay-profile high   Official-range stress delays
  --plan-comm MS         Override plan communication time
  --problem NAME         Bench problem alias (default iron_harvest; use
                         iron_mini for the 2000-agent proxy that fits 19GB dev)
  --tickdump             Build/run the instrumented binary so the SolverStats
                         ss_* STOP-reason split (empty_queue/dependency/...) emits
  --dry-run              Print commands and output paths only
  --self-test            Run parser/aggregate self-test and exit
EOF
}

while [ $# -gt 0 ]; do
    case "$1" in
        --caps) CAPS="$2"; shift 2 ;;
        --ticks) TICKS="$2"; shift 2 ;;
        --seeds) SEEDS="$2"; shift 2 ;;
        --run-name) RUN_NAME="$2"; shift 2 ;;
        --overwrite) OVERWRITE=true; shift ;;
        --no-compile) NO_COMPILE=true; shift ;;
        --local) LOCAL_FLAG="--local"; shift ;;
        --delay-profile) DELAY_PROFILE="$2"; shift 2 ;;
        --plan-comm) PLAN_COMM="$2"; shift 2 ;;
        --problem) PROBLEM="$2"; shift 2 ;;
        --tickdump) TICKDUMP_FLAG="--tickdump"; shift ;;
        --dry-run) DRY_RUN=true; shift ;;
        --self-test) SELF_TEST=true; shift ;;
        --help) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 1 ;;
    esac
done

require_positive_int() {
    local name="$1" value="$2"
    if ! [[ "$value" =~ ^[1-9][0-9]*$ ]]; then
        echo "ERROR: $name must be a positive integer, got '$value'" >&2
        exit 1
    fi
}

require_nonnegative_int() {
    local name="$1" value="$2"
    if ! [[ "$value" =~ ^[0-9]+$ ]]; then
        echo "ERROR: $name must be a non-negative integer, got '$value'" >&2
        exit 1
    fi
}

# Refuse to launch the 10k-agent iron arm on a host too small to fit the Docker
# memory cap with headroom. The sweep forces BENCH_FORCE_BIG=1 (it bypasses
# bench.sh's >=48GB guard on purpose, since the 19GB dev box runs iron fine at
# ~0.75GB), but that bypass is only safe where the LORR_IRON_MEM Docker cap
# actually fits in physical RAM: on an 8GB host a 12g cap is larger than RAM, so
# the container can drive the host into swap (the 2026-06 sshd-starvation
# outage) before Docker's own --memory kill fires. The remote dev box (19GB)
# passes; the local Mac (8GB) is refused unless explicitly overridden.
require_fit_host() {
    if [ "$DRY_RUN" = true ] || [ -n "$LOCAL_FLAG" ]; then return 0; fi
    if [ "${IRON_SWEEP_FORCE:-0}" = "1" ]; then return 0; fi
    local mem="${LORR_IRON_MEM:-12g}"
    local cap_gib
    case "$mem" in
        *[gG]) cap_gib="${mem%[gG]}"; cap_gib="${cap_gib%.*}" ;;
        *) cap_gib=12 ;;  # non-g form: assume the 12g default class
    esac
    local kb=""
    if [ -r /proc/meminfo ]; then
        kb=$(grep MemTotal /proc/meminfo 2>/dev/null | awk '{print $2}' || true)
    fi
    if [ -z "$kb" ]; then
        local bytes
        bytes=$(sysctl -n hw.memsize 2>/dev/null || echo 0)
        kb=$(( bytes / 1024 ))
    fi
    local host_gib=$(( kb / 1024 / 1024 ))
    local need=$(( cap_gib + 3 ))  # Docker cap + ~3GiB for OS/sshd
    if [ "$host_gib" -lt "$need" ]; then
        echo "ERROR: iron 10k needs the ${mem} Docker cap to fit in RAM + headroom" >&2
        echo "       (>= ${need}GiB physical); this host has ${host_gib}GiB." >&2
        echo "       Run it on the remote dev box (make remote-iron-cap-sweep)," >&2
        echo "       lower LORR_IRON_MEM, pass --local, or set IRON_SWEEP_FORCE=1." >&2
        exit 1
    fi
}

require_positive_int "--ticks" "$TICKS"
require_positive_int "--seeds" "$SEEDS"
if [ -z "$CAPS" ]; then
    echo "ERROR: --caps must contain at least one cap value" >&2
    exit 1
fi
for cap in $CAPS; do
    require_nonnegative_int "--caps" "$cap"
done
if [ -z "$RUN_NAME" ] || [[ "$RUN_NAME" == /* ]] || [[ "$RUN_NAME" == *"/"* ]] || [[ "$RUN_NAME" == *".."* ]]; then
    echo "ERROR: --run-name must be a simple directory name under results/, got '$RUN_NAME'" >&2
    exit 1
fi
if [ -n "$PLAN_COMM" ]; then require_positive_int "--plan-comm" "$PLAN_COMM"; fi
if [ -n "$DELAY_PROFILE" ] && [ "$DELAY_PROFILE" != "high" ]; then
    echo "ERROR: --delay-profile supports only: high" >&2
    exit 1
fi

RUN_DIR="$PROJECT_DIR/results/$RUN_NAME"
CSV="$RUN_DIR/summary.csv"
AGG="$RUN_DIR/aggregate.csv"
SUMMARY_HEADER="cap,seed,tasks,makespan,planner_errors,schedule_errors,entry_timeouts,agent_max_counter,gg_usage_sum_squares,peak_rss_kb,elapsed,planner_timeout_lines,resmon_wall_ms_p50,resmon_wall_ms_max,resmon_wall_ms_over_budget_ticks,resmon_peak_rss_mb,ss_empty_queue,ss_dependency,ss_delay,ss_overrun,json,log"

print_cmd() {
    printf '+'
    printf ' %q' "$@"
    printf '\n'
}

run_cmd() {
    print_cmd "$@"
    if [ "$DRY_RUN" != true ]; then
        "$@"
    fi
}

prepare_run_dir() {
    if [ "$DRY_RUN" = true ]; then
        echo "run_dir=$RUN_DIR"
        echo "summary_csv=$CSV"
        return
    fi
    if [ -e "$RUN_DIR" ] && [ "$OVERWRITE" != true ]; then
        echo "ERROR: $RUN_DIR already exists; pass --overwrite or choose --run-name" >&2
        exit 1
    fi
    if [ "$OVERWRITE" = true ]; then
        rm -rf "$RUN_DIR"
    fi
    mkdir -p "$RUN_DIR"
    echo "$SUMMARY_HEADER" > "$CSV"
}

append_summary() {
    local cap="$1" seed="$2" json_file="$3" log_file="$4" time_file="$5"
    python3 - "$cap" "$seed" "$json_file" "$log_file" "$time_file" "$CSV" "$SCRIPT_DIR" <<'PY'
import csv
import json
import math
import re
import sys
from pathlib import Path

cap, seed, json_file, log_file, time_file, csv_file, script_dir = sys.argv[1:]
sys.path.insert(0, script_dir)
from kpi_extra import parse_solver_stats_dump
data = json.loads(Path(json_file).read_text())

WALL_BUDGET_MS = 1000.0
PLANNER_TIMEOUT_RE = re.compile(r"planner.*timeout", re.IGNORECASE)
WALL_MS_RE = re.compile(r"\bwall_ms[=: ]+(-?[0-9]+(?:\.[0-9]+)?)\b")
PEAK_RSS_MB_RE = re.compile(r"\bpeak_rss_mb[=: ]+(-?[0-9]+(?:\.[0-9]+)?)\b")

def percentile(values, p):
    if not values:
        return None
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    rank = (len(ordered) - 1) * p / 100.0
    low = math.floor(rank)
    high = math.ceil(rank)
    if low == high:
        return ordered[int(rank)]
    return ordered[low] + (ordered[high] - ordered[low]) * (rank - low)

def fmt_float(value):
    if value is None:
        return ""
    text = f"{value:.3f}".rstrip("0").rstrip(".")
    return text if text else "0"

def parse_log_metrics(path):
    planner_timeout_lines = 0
    wall_ms_values = []
    peak_rss_mb_values = []
    log_path = Path(path)
    if not log_path.exists():
        return planner_timeout_lines, wall_ms_values, peak_rss_mb_values
    for line in log_path.read_text(errors="replace").splitlines():
        if PLANNER_TIMEOUT_RE.search(line):
            planner_timeout_lines += 1
        if "RESMON" not in line and "status" not in line.lower():
            continue
        wall_match = WALL_MS_RE.search(line)
        if wall_match:
            wall_ms_values.append(float(wall_match.group(1)))
        peak_match = PEAK_RSS_MB_RE.search(line)
        if peak_match:
            peak_rss_mb_values.append(float(peak_match.group(1)))
    return planner_timeout_lines, wall_ms_values, peak_rss_mb_values

peak_rss = ""
elapsed = ""
time_path = Path(time_file)
if time_path.exists():
    for line in time_path.read_text(errors="replace").splitlines():
        if "Maximum resident set size" in line:
            peak_rss = line.rsplit(":", 1)[-1].strip()
        elif "Elapsed (wall clock) time" in line:
            elapsed = line.rsplit(":", 1)[-1].strip()

planner_timeout_lines, wall_ms_values, peak_rss_mb_values = parse_log_metrics(log_file)
wall_ms_p50 = percentile(wall_ms_values, 50)
wall_ms_max = max(wall_ms_values) if wall_ms_values else None
resmon_peak_rss_mb = max(peak_rss_mb_values) if peak_rss_mb_values else None

ss = parse_solver_stats_dump(log_file)
row = {
    "cap": cap,
    "seed": seed,
    "tasks": data.get("numTaskFinished", ""),
    "makespan": data.get("makespan", ""),
    "planner_errors": data.get("numPlannerErrors", ""),
    "schedule_errors": data.get("numScheduleErrors", ""),
    "entry_timeouts": data.get("numEntryTimeouts", ""),
    "agent_max_counter": data.get("agentMaxCounter", ""),
    "gg_usage_sum_squares": data.get("ggUsageSumSquares", ""),
    "peak_rss_kb": peak_rss,
    "elapsed": elapsed,
    "planner_timeout_lines": planner_timeout_lines,
    "resmon_wall_ms_p50": fmt_float(wall_ms_p50),
    "resmon_wall_ms_max": fmt_float(wall_ms_max),
    "resmon_wall_ms_over_budget_ticks": sum(1 for value in wall_ms_values if value >= WALL_BUDGET_MS),
    "resmon_peak_rss_mb": fmt_float(resmon_peak_rss_mb),
    "ss_empty_queue": ss["ss_empty_queue_stop_ticks"],
    "ss_dependency": ss["ss_congestion_stall_ticks"],
    "ss_delay": ss["ss_exogenous_freeze_ticks"],
    "ss_overrun": ss["ss_executor_overrun_wait_ticks"],
    "json": json_file,
    "log": log_file,
}
with open(csv_file, newline="") as header_file:
    fieldnames = next(csv.reader(header_file))
with open(csv_file, "a", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=fieldnames)
    writer.writerow(row)
PY
}

write_aggregate() {
    if [ "$DRY_RUN" = true ]; then
        echo "aggregate_csv=$AGG"
        return
    fi
    python3 - "$CSV" "$AGG" <<'PY'
import csv
import math
import re
import statistics
import sys
from collections import defaultdict
from pathlib import Path

csv_file, agg_file = sys.argv[1:]
WALL_BUDGET_MS = 1000.0
PLANNER_TIMEOUT_RE = re.compile(r"planner.*timeout", re.IGNORECASE)
WALL_MS_RE = re.compile(r"\bwall_ms[=: ]+(-?[0-9]+(?:\.[0-9]+)?)\b")

def parse_int(value):
    if value in ("", None):
        return None
    return int(float(value))

def parse_float(value):
    if value in ("", None):
        return None
    return float(value)

def percentile(values, p):
    if not values:
        return None
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    rank = (len(ordered) - 1) * p / 100.0
    low = math.floor(rank)
    high = math.ceil(rank)
    if low == high:
        return ordered[int(rank)]
    return ordered[low] + (ordered[high] - ordered[low]) * (rank - low)

def fmt_float(value):
    if value is None:
        return ""
    text = f"{value:.3f}".rstrip("0").rstrip(".")
    return text if text else "0"

def parse_log_metrics(path):
    planner_timeout_lines = 0
    wall_ms_values = []
    if not path:
        return planner_timeout_lines, wall_ms_values
    log_path = Path(path)
    if not log_path.exists():
        return planner_timeout_lines, wall_ms_values
    for line in log_path.read_text(errors="replace").splitlines():
        if PLANNER_TIMEOUT_RE.search(line):
            planner_timeout_lines += 1
        if "RESMON" not in line and "status" not in line.lower():
            continue
        wall_match = WALL_MS_RE.search(line)
        if wall_match:
            wall_ms_values.append(float(wall_match.group(1)))
    return planner_timeout_lines, wall_ms_values

groups = defaultdict(list)
with open(csv_file, newline="") as f:
    for row in csv.DictReader(f):
        if row.get("tasks"):
            groups[row["cap"]].append(row)

rows = []
for cap, cap_rows in groups.items():
    tasks = [int(row["tasks"]) for row in cap_rows if row.get("tasks")]
    peak_rss_values = [
        value for value in (parse_int(row.get("peak_rss_kb")) for row in cap_rows)
        if value is not None
    ]
    # RESMON peak_rss is the robust RSS source (always logged); peak_rss_kb above
    # is from GNU time and is empty when /usr/bin/time is absent on the host.
    resmon_peak_rss_values = [
        value for value in (parse_float(row.get("resmon_peak_rss_mb")) for row in cap_rows)
        if value is not None
    ]
    planner_timeout_lines = 0
    wall_ms_values = []
    for row in cap_rows:
        log_timeout_lines, log_wall_ms_values = parse_log_metrics(row.get("log", ""))
        planner_timeout_lines += log_timeout_lines
        wall_ms_values.extend(log_wall_ms_values)
    if not wall_ms_values:
        wall_ms_values = [
            value for value in (parse_float(row.get("resmon_wall_ms_max")) for row in cap_rows)
            if value is not None
        ]
    if planner_timeout_lines == 0:
        planner_timeout_lines = sum(parse_int(row.get("planner_timeout_lines")) or 0 for row in cap_rows)
    wall_ms_p50 = percentile(wall_ms_values, 50)
    wall_ms_max = max(wall_ms_values) if wall_ms_values else None
    wall_over_budget = sum(1 for value in wall_ms_values if value >= WALL_BUDGET_MS)
    unsafe_reasons = []
    if planner_timeout_lines > 0:
        unsafe_reasons.append("planner_timeout")
    if wall_ms_max is not None and wall_ms_max >= WALL_BUDGET_MS:
        unsafe_reasons.append("wall_ms_over_budget")
    if not tasks:
        unsafe_reasons.append("missing_tasks")
    rows.append({
        "cap": cap,
        "n": len(tasks),
        "mean_tasks": f"{statistics.mean(tasks):.3f}" if tasks else "",
        "min_tasks": min(tasks) if tasks else "",
        "max_tasks": max(tasks) if tasks else "",
        "peak_rss_kb_max": max(peak_rss_values) if peak_rss_values else "",
        "resmon_peak_rss_mb_max": fmt_float(max(resmon_peak_rss_values) if resmon_peak_rss_values else None),
        "planner_timeout_lines": planner_timeout_lines,
        "resmon_wall_ms_p50": fmt_float(wall_ms_p50),
        "resmon_wall_ms_max": fmt_float(wall_ms_max),
        "resmon_wall_ms_over_budget_ticks": wall_over_budget,
        "safe_for_best": "false" if unsafe_reasons else "true",
        "unsafe_reason": ";".join(unsafe_reasons),
    })
rows.sort(key=lambda r: (r["safe_for_best"] != "true", -float(r["mean_tasks"] or 0), int(r["cap"])))
with open(agg_file, "w", newline="") as f:
    writer = csv.DictWriter(
        f,
        fieldnames=[
            "cap",
            "n",
            "mean_tasks",
            "min_tasks",
            "max_tasks",
            "peak_rss_kb_max",
            "resmon_peak_rss_mb_max",
            "planner_timeout_lines",
            "resmon_wall_ms_p50",
            "resmon_wall_ms_max",
            "resmon_wall_ms_over_budget_ticks",
            "safe_for_best",
            "unsafe_reason",
        ],
    )
    writer.writeheader()
    writer.writerows(rows)
safe_rows = [row for row in rows if row["safe_for_best"] == "true"]
if safe_rows:
    best = safe_rows[0]
    print(f"best_cap={best['cap']} mean_tasks={best['mean_tasks']} n={best['n']} safe_for_best=true")
else:
    print("best_cap=NONE safe_for_best=false")
print(f"aggregate_csv={agg_file}")
PY
}

self_test() {
    local tmp
    tmp="$(mktemp -d "${TMPDIR:-/tmp}/iron-cap-sweep.XXXXXX")"
    trap 'rm -rf "$tmp"' RETURN

    CSV="$tmp/summary.csv"
    AGG="$tmp/aggregate.csv"
    echo "$SUMMARY_HEADER" > "$CSV"

    local safe_json="$tmp/safe.json"
    local safe_log="$tmp/safe.log"
    local safe_time="$tmp/safe.time"
    local unsafe_json="$tmp/unsafe.json"
    local unsafe_log="$tmp/unsafe.log"
    local unsafe_time="$tmp/unsafe.time"

    cat > "$safe_json" <<'JSON'
{"numTaskFinished":100,"makespan":3000,"numPlannerErrors":0,"numScheduleErrors":0,"numEntryTimeouts":0}
JSON
    cat > "$safe_log" <<'LOG'
[RESMON tick=0 wall_ms=900.0 cpu_ms=910.0 rss_mb=700 peak_rss_mb=700]
[RESMON tick=10 wall_ms=920.0 cpu_ms=930.0 rss_mb=710 peak_rss_mb=710]
{"_ss":1,"v":4,"t":10,"c":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1234567]}
LOG
    cat > "$safe_time" <<'TIME'
Maximum resident set size (kbytes): 1000
Elapsed (wall clock) time (h:mm:ss or m:ss): 0:03.00
TIME

    cat > "$unsafe_json" <<'JSON'
{"numTaskFinished":200,"makespan":3000,"numPlannerErrors":0,"numScheduleErrors":0,"numEntryTimeouts":0}
JSON
    cat > "$unsafe_log" <<'LOG'
[2026-06-23 04:19:25.000000] [x] [info]    [timetick=0] planner timeout
[RESMON tick=0 wall_ms=1100.0 cpu_ms=1110.0 rss_mb=900 peak_rss_mb=900]
LOG
    cat > "$unsafe_time" <<'TIME'
Maximum resident set size (kbytes): 2000
Elapsed (wall clock) time (h:mm:ss or m:ss): 0:04.00
TIME

    append_summary 800 1 "$safe_json" "$safe_log" "$safe_time"
    append_summary 1200 1 "$unsafe_json" "$unsafe_log" "$unsafe_time"
    write_aggregate
    cat "$CSV"
    cat "$AGG"
    echo "iron_cap_sweep_self_test=ok"
}

if [ "$SELF_TEST" = true ]; then
    self_test
    exit 0
fi

# Footgun guard: the real (non-dry, non-local) sweep launches the 10k iron arm
# under a Docker memory cap; refuse if this host is too small to hold it without
# swapping (e.g. `make iron-cap-sweep` on the 8GB Mac). Skipped for --dry-run,
# --local, and IRON_SWEEP_FORCE=1. The 19GB remote passes.
require_fit_host

prepare_run_dir

if [ "$NO_COMPILE" != true ]; then
    compile_env=(env BENCH_FORCE_BIG=1 LORR_IRON_MEM="${LORR_IRON_MEM:-12g}")
    compile_args=(--compile-only)
    if [ -n "$TICKDUMP_FLAG" ]; then compile_args+=("$TICKDUMP_FLAG"); fi
    if [ -n "$LOCAL_FLAG" ]; then compile_args+=("$LOCAL_FLAG"); fi
    run_cmd "${compile_env[@]}" bash "$SCRIPT_DIR/bench.sh" "${compile_args[@]}"
fi

for cap in $CAPS; do
    for seed in $(seq 1 "$SEEDS"); do
        tag="cap${cap}"
        suffix="_s${seed}_${tag}"
        if [ -n "$DELAY_PROFILE" ]; then suffix="_dhigh${suffix}"; fi
        json_file="$RUN_DIR/${PROBLEM}${suffix}.json"
        log_file="$RUN_DIR/${PROBLEM}${suffix}.log"
        time_file="$RUN_DIR/${PROBLEM}${suffix}.time"
        bench_args=(--problem "$PROBLEM" --ticks "$TICKS" --no-compile --seed "$seed" --out-tag "$tag")
        if [ -n "$TICKDUMP_FLAG" ]; then bench_args+=("$TICKDUMP_FLAG"); fi
        if [ -n "$LOCAL_FLAG" ]; then bench_args+=("$LOCAL_FLAG"); fi
        if [ -n "$DELAY_PROFILE" ]; then bench_args+=(--delay-profile "$DELAY_PROFILE"); fi
        if [ -n "$PLAN_COMM" ]; then bench_args+=(--plan-comm "$PLAN_COMM"); fi
        run_env=(
            env
            BENCH_FORCE_BIG=1
            LORR_IRON_MEM="${LORR_IRON_MEM:-12g}"
            LORR_RUN_DIR="$RUN_DIR"
            LORR_SKIP_POST=1
            LORR_CAP="$cap"
        )
        run_cmd "${run_env[@]}" bash "$SCRIPT_DIR/bench.sh" "${bench_args[@]}"
        if [ "$DRY_RUN" != true ]; then
            if [ ! -f "$json_file" ]; then
                echo "ERROR: expected output missing for cap=$cap seed=$seed: $json_file" >&2
                echo "       Check log/time for OOM kill, Docker memory pressure, or planner timeout: $log_file $time_file" >&2
                exit 1
            fi
            append_summary "$cap" "$seed" "$json_file" "$log_file" "$time_file"
        fi
    done
done

write_aggregate
echo "iron_cap_sweep_results=$RUN_DIR"
