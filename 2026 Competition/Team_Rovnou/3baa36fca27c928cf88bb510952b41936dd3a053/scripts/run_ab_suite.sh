#!/usr/bin/env bash
# Sequential A/B experiment suite runner.
#
# Exists so experiments are launched from a COMMITTED script instead of
# fragile multi-level ssh quoting (which has already caused SIGPIPE-killed
# suites and 11 orphaned Docker containers silently contaminating
# wall-clock-budgeted measurements). Runs each experiment line in order,
# logging to results/ab/<name>.log, and writes <marker> when finished.
#
# Usage:
#   nohup bash scripts/run_ab_suite.sh <suite-file> <marker-path> &
#
# Suite file format (one experiment per line):
#   <name> | <envA> | <envB> | <ab_bench options...>
# Lines starting with # and blank lines are skipped.
#
# Example line:
#   i1_hd | | LORR_DELAY_AWARE=off | --problem random --seeds 6 --delay-profile high
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
SUITE_FILE="${1:?usage: run_ab_suite.sh <suite-file> <marker-path>}"
MARKER="${2:?usage: run_ab_suite.sh <suite-file> <marker-path>}"


# Host-global experiment mutex: concurrent suites have repeatedly
# contaminated wall-clock-budgeted measurements (three incidents on
# 2026-06-10). Client-side serialization failed every time; the host
# enforces it now. Waits up to 2h for the lock.
# Suite-level single compile: experiments share one binary (arms differ
# only by env knobs), saving ~1-2 min per experiment.
exec 9>/tmp/lorr_exp.lock
if ! flock -w 7200 9; then
bash "$(dirname "$0")/bench.sh" --compile-only || exit 1
export AB_SKIP_COMPILE=1
    echo "ERROR: could not acquire /tmp/lorr_exp.lock" >&2
    exit 1
fi

LOG_DIR="$PROJECT_DIR/results/ab"
mkdir -p "$LOG_DIR"
rm -f "$MARKER"

# Refuse to start on a dirty host: leftover runs distort wall-clock budgets.
RUNNING=$(docker ps -q | wc -l)
if [ "$RUNNING" -gt 0 ]; then
    echo "ERROR: $RUNNING containers already running — clean up first" \
        | tee "$LOG_DIR/suite_error.log"
    echo "ABORTED" > "$MARKER"
    exit 1
fi

# fd 3 feeds the loop; children get /dev/null stdin so they cannot slurp
# the remaining suite lines (this exact bug truncated a 4-experiment suite
# to 1 on 2026-06-10).
while IFS='|' read -u3 -r name env_a env_b opts; do
    name="$(echo "$name" | xargs)"
    [ -z "$name" ] && continue
    case "$name" in \#*) continue ;; esac
    env_a="$(echo "$env_a" | xargs)"
    env_b="$(echo "$env_b" | xargs)"
    opts="$(echo "$opts" | xargs)"
    echo "==> [$(date +%H:%M:%S)] experiment: $name"
    # shellcheck disable=SC2086
    bash "$SCRIPT_DIR/ab_bench.sh" "$env_a" "$env_b" $opts \
        > "$LOG_DIR/${name}.log" 2>&1 < /dev/null
    ec=$?
    # Immediately archive outputs: something swept results/ab mid-suite on
    # 2026-06-10 (open files kept streaming into unlinked inodes; visible
    # logs/CSVs froze or vanished while experiments "succeeded").
    ARCH="$PROJECT_DIR/results/ab_archive/${name}_$(date +%H%M%S)"
    mkdir -p "$ARCH"
    cp "$LOG_DIR/${name}.log" "$ARCH/" 2>/dev/null
    latest_csv=$(ls -t "$LOG_DIR"/*.csv 2>/dev/null | head -1)
    [ -n "$latest_csv" ] && cp "$latest_csv" "$ARCH/"
    echo "    exit=$ec log=$LOG_DIR/${name}.log arch=$ARCH"
done 3< "$SUITE_FILE"

echo "DONE" > "$MARKER"
