#!/usr/bin/env bash
# Guard test that plugs the lorrh harness into the repo's meta-test network.
#
# harness/ is gitignored, so a clean clone will NOT contain it. This tracked
# test MUST therefore skip gracefully (exit 0) when the harness directory is
# absent -- a clean checkout must never fail here.
#
# Testing hook: override the harness location with the HARNESS_DIR env var.
# Point it at a nonexistent path to exercise the skip branch, e.g.
#     HARNESS_DIR=/no/such/dir bash tests/harness_guard_test.sh
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
HARNESS_DIR="${HARNESS_DIR:-$ROOT_DIR/harness}"

fail() { echo "harness_guard_test: FAIL: $*" >&2; exit 1; }

# Clean clone (or explicit override): harness/ absent -> skip, do not fail.
if [ ! -d "$HARNESS_DIR" ]; then
    echo "harness_guard_test: skip: harness/ not present ($HARNESS_DIR)"
    exit 0
fi

require_fixed() {
    local file="$1" text="$2" message="$3"
    grep -Fq "$text" "$file" || fail "$message"
}

# --- Plan-document invariants the harness depends on -------------------------
# Same grep-enforced-invariant trick as planning_docs_guard_test.sh: keep the
# plan from silently losing a load-bearing decision.
PLAN_DOC="$ROOT_DIR/docs/HARNESS_PLAN.md"
test -f "$PLAN_DOC" || fail "missing docs/HARNESS_PLAN.md"
for token in \
    "UNDERPOWERED" \
    "A/A" \
    "SHIP-1" \
    "disjoint" \
    "harness/knowledge" \
    "runner 非対称" \
    "物理"; do
    require_fixed "$PLAN_DOC" "$token" \
        "HARNESS_PLAN.md lost invariant token '$token'"
done

# --- Calibration/freeze ORDER (§13): the single most valuable line -----------
# Golden fixtures must not be frozen on an uncalibrated floor. Either the noise
# floor is still an explicit placeholder (calibrated: false) -- in which case
# fixtures are allowed to carry the placeholder marker -- or calibration is
# done (calibrated: true), in which case NO golden fixture may still carry
# "placeholder-pending-AA-calibration". Anything else silently violates the
# calibrate -> freeze order.
NOISE="$HARNESS_DIR/configs/noise_floor.yaml"
test -f "$NOISE" || fail "missing configs/noise_floor.yaml"
GOLDEN_DIR="$HARNESS_DIR/tests/golden"
if grep -Eq '^calibrated:[[:space:]]*false([[:space:]]|$)' "$NOISE"; then
    :  # placeholder floors: fixtures may still carry the placeholder marker
elif grep -Eq '^calibrated:[[:space:]]*true([[:space:]]|$)' "$NOISE"; then
    if grep -rlq "placeholder-pending-AA-calibration" "$GOLDEN_DIR" 2>/dev/null; then
        fail "noise_floor calibrated:true but golden fixtures still carry \
'placeholder-pending-AA-calibration' (§13 calibrate->freeze order violated)"
    fi
else
    fail "noise_floor.yaml must declare 'calibrated: true' or 'calibrated: false'"
fi

# --- Verdict-finalization gate (§3-3, the other half of the same sentence) ---
# Blocking the fixture freeze is not enough: a verdict must not be FINALIZED on
# a placeholder floor either. The ledger refuses it (CalibrationError) and the
# decision tree stamps it PROVISIONAL, which in turn bars promotion to
# 'accepted'. These three symbols are the whole gate; losing any one of them
# silently re-opens the hole an audit already found once.
require_fixed "$HARNESS_DIR/lorrh/memory.py" "class CalibrationError" \
    "lorrh/memory.py lost the §3-3 verdict-finalization gate (CalibrationError)"
require_fixed "$HARNESS_DIR/lorrh/stats.py" "PROVISIONAL_PREFIX" \
    "lorrh/stats.py lost the §3-3 PROVISIONAL stamp"
require_fixed "$HARNESS_DIR/lorrh/memory.py" "_PROVISIONAL_PREFIX" \
    "lorrh/memory.py no longer bars promoting a PROVISIONAL verdict"

# --- Harness self-checks (pytest + lorrh selftest) via the harness entry -----
bash "$HARNESS_DIR/tests/guard.sh" \
    || fail "harness self-checks failed (see guard.sh output above)"

echo "harness_guard_test: ok"
