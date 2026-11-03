#!/usr/bin/env bash
# bake_guide.sh -- S0a record-and-freeze harvest: run the SHIPPED planner on a
# problem and capture the converged live FW field as a .w artifact
# (static_guidance.h v1 format). The per-episode dump overwrites, so the file
# left at the end is the last episode's converged field = the steady-state
# record. Bucket is stamped from the post-cap ACTIVE count automatically.
#
#   bash scripts/bake_guide.sh <problem> [ticks=1500] [outdir=artifacts/guide]
#
# Produces <outdir>/<problem>.w and prints the [GUIDE_BAKE] dump line.
set -uo pipefail
cd "$(dirname "$0")/.."
PROBLEM="${1:?usage: bake_guide.sh <problem> [ticks] [outdir]}"
TICKS="${2:-1500}"
OUTDIR="${3:-artifacts/guide}"
mkdir -p "$OUTDIR"
W_PATH="$OUTDIR/${PROBLEM}.w"

LORR_STATIC_GUIDE_DUMP_FILE="$W_PATH" LORR_GUIDE_BAKE_LOG=on \
    bash scripts/bench.sh --problem "$PROBLEM" --ticks "$TICKS" \
    --local --no-compile --allow-dirty > "$OUTDIR/${PROBLEM}.bake.log" 2>&1
rc=$?
if [ $rc -ne 0 ] || [ ! -s "$W_PATH" ]; then
    echo "bake FAILED (rc=$rc, artifact $([ -s "$W_PATH" ] && echo present || echo missing))" >&2
    grep -hE "\[GUIDE_BAKE\]|ERROR" "$OUTDIR/${PROBLEM}.bake.log" 2>/dev/null | tail -3 >&2
    grep -hE "\[GUIDE_BAKE\] dump" "results/latest/${PROBLEM}.log" 2>/dev/null | tail -2 >&2
    exit 1
fi
echo "baked $W_PATH ($(wc -c < "$W_PATH") bytes)"
grep -hE "\[GUIDE_BAKE\] dump" "results/latest/${PROBLEM}.log" 2>/dev/null | tail -1
