#!/usr/bin/env bash
# Guard tests for MEASUREMENT_HARDENING H1/H2.
#
# These tests stay cheap: they exercise the shell/Python contract surfaces with
# fixture logs instead of launching the full benchmark binary.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
VERIFY="$ROOT_DIR/scripts/verify_knobs.py"
BENCH="$ROOT_DIR/scripts/bench.sh"
AB="$ROOT_DIR/scripts/ab_bench.sh"
DRIVER="$ROOT_DIR/src/driver.cpp"
CMAKE="$ROOT_DIR/CMakeLists.txt"

tmpdir="$(mktemp -d)"
trap 'rm -rf "$tmpdir"' EXIT

ok_log="$tmpdir/ok.log"
bad_log="$tmpdir/bad.log"
missing_log="$tmpdir/missing.log"
missing_build_log="$tmpdir/missing_build.log"

cat > "$ok_log" <<'LOG'
[BUILD] stamp=abc1234-20260707T000000Z
[Knobs] lns=on wlns_lacam=on cap=1200 guide_ms=-1
LOG

cat > "$bad_log" <<'LOG'
[BUILD] stamp=abc1234-20260707T000000Z
[Knobs] lns=off wlns_lacam=on cap=1200 guide_ms=-1
LOG

cat > "$missing_log" <<'LOG'
[BUILD] stamp=abc1234-20260707T000000Z
LOG

cat > "$missing_build_log" <<'LOG'
[Knobs] lns=on
LOG

python3 "$VERIFY" --expect "$ok_log" 'lns=on,wlns_lacam=on,cap=1200,guide_ms=-1'
if python3 "$VERIFY" --expect "$bad_log" 'lns=on,wlns_lacam=on'; then
    echo "expected --expect mismatch to fail" >&2
    exit 1
fi
if python3 "$VERIFY" --expect "$missing_log" 'lns=on'; then
    echo "expected --expect banner-missing case to fail" >&2
    exit 1
fi

python3 "$VERIFY" --build-stamp "$ok_log" abc1234
if python3 "$VERIFY" --build-stamp "$ok_log" deadbee; then
    echo "expected build stamp mismatch to fail" >&2
    exit 1
fi
if python3 "$VERIFY" --build-stamp "$missing_build_log" abc1234; then
    echo "expected missing [BUILD] stamp to fail" >&2
    exit 1
fi

grep -Eq -- '--expect' "$BENCH"
grep -Eq -- '--allow-stale' "$BENCH"
grep -Eq 'mark_invalid_result' "$BENCH"
grep -Eq 'validate_run_artifacts' "$BENCH"
grep -Eq 'run_problem_checked' "$BENCH"
grep -Eq 'LORR_BUILD_STAMP=' "$BENCH"
grep -Eq 'verify_knobs.py" --expect' "$BENCH"
grep -Eq 'verify_knobs.py" --build-stamp' "$BENCH"

grep -Eq -- '--expect-a' "$AB"
grep -Eq -- '--expect-b' "$AB"
grep -Eq 'EXPECT_A' "$AB"
grep -Eq 'EXPECT_B' "$AB"

grep -Eq 'LORR_BUILD_STAMP' "$CMAKE"
grep -Eq 'target_compile_definitions\(lifelong PRIVATE LORR_BUILD_STAMP=' "$CMAKE"
grep -Eq '\[BUILD\] stamp=' "$DRIVER"

echo "measurement_hardening_guard_test: ok"
