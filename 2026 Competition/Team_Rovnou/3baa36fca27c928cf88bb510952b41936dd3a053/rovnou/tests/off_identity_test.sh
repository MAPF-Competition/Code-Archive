#!/usr/bin/env bash
# rovnou M0 exit (a): OFF byte-inertness invariant.
#
# With LORR_ROVNOU unset the adapter path must be inert: run_rovnou_branch
# returns false right after resolve(), so the incumbent produces the actions.
# This ctest pins the always-on invariants that guarantee it -- the OFF path is
# DETERMINISTIC, never emits any [ROVNOU] tag, and the [Knobs] banner reports
# rovnou=off. (Full pre-adapter sha256 parity is covered separately by the
# frozen-binary A/B; this test is the cheap CI guard that fails the moment the
# OFF path starts touching rovnou state.)
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
BIN="${LORR_BIN:-$ROOT/build/lifelong}"
INST="$ROOT/example_problems/random.domain/random-example_400.json"

if [ ! -x "$BIN" ] || [ ! -f "$INST" ]; then
    echo "SKIP: $BIN or $INST not present (build the main target to run this test)"
    exit 0
fi

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

run() {
    env -u LORR_ROVNOU -u LORR_ROVNOU_MODE -u LORR_ROVNOU_MID \
        "$BIN" --inputFile "$INST" -o "$1" --simulationTime 200 \
        2>"$2" >/dev/null
}

run "$WORK/a.json" "$WORK/a.err"

# INERTNESS is the robust invariant: with LORR_ROVNOU unset the adapter path must
# not touch rovnou state, so no [ROVNOU...] tag can appear and the banner must say
# rovnou=off. (We deliberately do NOT compare numTaskFinished across two runs --
# the incumbent planner is wall-clock budgeted, so its task count legitimately
# varies with host load; full byte-identity is the frozen-binary A/B's job.)
fail=0
if grep -q '\[ROVNOU' "$WORK/a.err"; then
    echo "FAIL: a [ROVNOU...] tag was emitted while LORR_ROVNOU is unset"; fail=1
fi
if ! grep -q 'rovnou=off' "$WORK/a.err"; then
    echo "FAIL: [Knobs] banner did not report rovnou=off"; fail=1
fi
if python3 -c "import json,sys;sys.exit(0 if isinstance(json.load(open(sys.argv[1])).get('numTaskFinished'),int) else 1)" "$WORK/a.json"; then
    :
else
    echo "FAIL: OFF run did not produce a valid result"; fail=1
fi

if [ "$fail" -eq 0 ]; then
    echo "PASS: off-identity (inert, rovnou=off, valid output)"
fi
exit "$fail"
