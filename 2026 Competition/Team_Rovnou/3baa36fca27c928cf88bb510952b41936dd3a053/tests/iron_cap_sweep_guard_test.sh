#!/usr/bin/env bash
# Guard test: iron full-map cap sweep harness.
#
# The iron investigation must sweep the scheduler cap on the 10k-agent map with
# one shared binary and explicit big-host intent. This dry-run test keeps that
# workflow executable without connecting to the remote or launching Docker.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
MAKEFILE="$ROOT_DIR/Makefile"
SWEEP_SCRIPT="$ROOT_DIR/scripts/iron_cap_sweep.sh"
BENCH_SCRIPT="$ROOT_DIR/scripts/bench.sh"

fail() { echo "iron_cap_sweep_guard_test: FAIL: $*" >&2; exit 1; }

test -f "$SWEEP_SCRIPT" || fail "scripts/iron_cap_sweep.sh missing"
test -x "$SWEEP_SCRIPT" || fail "scripts/iron_cap_sweep.sh must be executable"

out="$("$SWEEP_SCRIPT" --dry-run --caps "800 1200" --ticks 7 --seeds 2 --run-name latest --overwrite 2>&1)"
default_out="$("$SWEEP_SCRIPT" --dry-run --caps "800" --seeds 1 --run-name latest --overwrite 2>&1)"
if "$SWEEP_SCRIPT" --dry-run --caps "800" --ticks 7 --seeds 1 --run-name '../bad' >/tmp/iron_sweep_bad.out 2>&1; then
    fail "sweep must reject unsafe run names"
fi
grep -Eq 'simple directory name under results' /tmp/iron_sweep_bad.out \
    || fail "unsafe run-name rejection must explain the constraint"

printf '%s\n' "$out" | grep -Eq 'bench\.sh --compile-only' \
    || fail "sweep must compile once before cap runs"
printf '%s\n' "$out" | grep -Eq 'BENCH_FORCE_BIG=1' \
    || fail "sweep must force explicit full-iron big-host intent"
printf '%s\n' "$out" | grep -Eq 'LORR_RUN_DIR=.*/results/latest' \
    || fail "sweep must isolate all cap outputs in one run dir"
printf '%s\n' "$out" | grep -Eq 'LORR_SKIP_POST=1' \
    || fail "per-cap runs must defer post-processing"
printf '%s\n' "$out" | grep -Eq 'LORR_CAP=800' \
    || fail "cap 800 arm missing"
printf '%s\n' "$out" | grep -Eq 'LORR_CAP=1200' \
    || fail "cap 1200 arm missing"
printf '%s\n' "$out" | grep -Eq -- '--problem iron_harvest' \
    || fail "sweep must target full 10k iron, not iron-mini"
# --problem / --tickdump overrides: iron_mini proxy (fits the 19GB dev host)
# plus the instrumented tickdump build so the SolverStats ss_* STOP-reason
# split emits. The default (no --problem) stays iron_harvest (asserted above).
mini_out="$("$SWEEP_SCRIPT" --dry-run --problem iron_mini --tickdump --caps "800" --seeds 1 --run-name latest --overwrite 2>&1)"
printf '%s\n' "$mini_out" | grep -Eq -- '--problem iron_mini' \
    || fail "--problem override must retarget the problem (iron_mini proxy)"
printf '%s\n' "$mini_out" | grep -Eq -- '--tickdump' \
    || fail "--tickdump must thread the instrumented build into the cap runs"
printf '%s\n' "$default_out" | grep -Eq -- '--ticks 3000' \
    || fail "iron cap sweep default must observe 3000 ticks"
printf '%s\n' "$out" | grep -Eq -- '--seed 2' \
    || fail "sweep must run requested seeds"
printf '%s\n' "$out" | grep -Eq -- '--out-tag cap1200' \
    || fail "cap values must be encoded in output names"
printf '%s\n' "$out" | grep -Eq 'summary\.csv' \
    || fail "sweep must produce a CSV summary"

"$SWEEP_SCRIPT" --self-test >/tmp/iron_sweep_self.out 2>&1 \
    || fail "sweep self-test failed: $(cat /tmp/iron_sweep_self.out)"
grep -Eq 'best_cap=800' /tmp/iron_sweep_self.out \
    || fail "safe cap must win over higher-task unsafe cap"
grep -Eq '1200,.*false,planner_timeout' /tmp/iron_sweep_self.out \
    || fail "aggregate must explain planner-timeout exclusions"
grep -Eq 'planner_timeout_lines' /tmp/iron_sweep_self.out \
    || fail "aggregate must expose planner timeout log counts"
grep -Eq 'resmon_wall_ms_p50' /tmp/iron_sweep_self.out \
    || fail "aggregate must expose RESMON wall p50"
grep -Eq 'resmon_wall_ms_max' /tmp/iron_sweep_self.out \
    || fail "aggregate must expose RESMON wall max"
grep -Eq 'peak_rss_kb_max' /tmp/iron_sweep_self.out \
    || fail "aggregate must expose per-cap peak RSS max"
grep -Eq 'resmon_peak_rss_mb_max' /tmp/iron_sweep_self.out \
    || fail "aggregate must expose the robust RESMON peak RSS (GNU-time independent)"
# STOP-reason split: the EMPTY_QUEUE counter must flow from the _ss log line
# through kpi_extra into summary.csv (the iron cap-utilization discriminator).
# self_test seeds safe.log with a distinctive empty_queue=1234567.
grep -Eq 'ss_empty_queue' /tmp/iron_sweep_self.out \
    || fail "summary must expose the ss_empty_queue STOP-reason column"
grep -Eq '1234567' /tmp/iron_sweep_self.out \
    || fail "ss_* must be parsed from the _ss log into summary.csv"

# Safety: the real (non-dry, non-local) sweep must REFUSE when the host cannot
# fit the Docker memory cap -- proving require_fit_host is WIRED INTO the run
# path, not merely defined. LORR_IRON_MEM=999g exceeds every host, so this
# refuses everywhere and exits before Docker. The refusal MESSAGE (not the exit
# code) is asserted, so a regression that drops the call cannot pass by failing
# later for some other reason.
LORR_IRON_MEM=999g "$SWEEP_SCRIPT" --caps 800 --run-name __fit_guard --overwrite \
    >/tmp/iron_sweep_fit.out 2>&1 || true
rm -rf "$ROOT_DIR/results/__fit_guard"
grep -Eq 'iron 10k needs the .* Docker cap to fit in RAM' /tmp/iron_sweep_fit.out \
    || fail "require_fit_host must be wired into the real run path (host-fit refusal missing)"
grep -Eq 'IRON_SWEEP_FORCE' /tmp/iron_sweep_fit.out \
    || fail "host-fit refusal must document the IRON_SWEEP_FORCE override"

grep -Eq 'iron_harvest\) echo "\$\{LORR_IRON_MEM:-12g\}"' "$BENCH_SCRIPT" \
    || fail "bench.sh must expose an iron-specific Docker memory cap"

grep -Eq '^IRON_SWEEP_TICKS \?= \$\(or \$\(TICKS\),3000\)' "$MAKEFILE" \
    || fail "iron cap sweep make default must be 3000 ticks"
grep -Eq '^iron-cap-sweep:' "$MAKEFILE" \
    || fail "local iron-cap-sweep make target missing"
grep -Eq '^remote-iron-cap-sweep: remote-push' "$MAKEFILE" \
    || fail "remote iron cap sweep must push provenance first"
make_out="$(make -n remote-iron-cap-sweep TICKS=7 SEEDS=2 IRON_CAPS='800 1200' 2>/dev/null)" \
    || fail "remote-iron-cap-sweep dry-run failed"
printf '%s\n' "$make_out" | grep -Eq 'scripts/iron_cap_sweep\.sh' \
    || fail "remote target must invoke the sweep script"
printf '%s\n' "$make_out" | grep -Eq -- "--caps '800 1200'|--caps \"800 1200\"" \
    || fail "remote target must pass IRON_CAPS"
printf '%s\n' "$make_out" | grep -Eq 'LORR_USE_PROVENANCE=1' \
    || fail "remote sweep must preserve local provenance"
printf '%s\n' "$make_out" | grep -Eq 'remote-fetch-latest' \
    || fail "remote sweep must fetch latest results back"
default_make_out="$(make -n remote-iron-cap-sweep SEEDS=1 IRON_CAPS='800' 2>/dev/null)" \
    || fail "remote-iron-cap-sweep default dry-run failed"
printf '%s\n' "$default_make_out" | grep -Eq -- '--ticks 3000' \
    || fail "remote iron cap sweep default must observe 3000 ticks"

# D1 enablement: IRON_SWEEP_PROBLEM / IRON_SWEEP_TICKDUMP must forward through
# the make target so the iron_mini tickdump cap sweep is ONE remote command,
# while the default (no overrides) stays the 10k iron score-build sweep.
prob_make_out="$(make -n remote-iron-cap-sweep IRON_SWEEP_PROBLEM=iron_mini IRON_SWEEP_TICKDUMP=1 IRON_CAPS='800' 2>/dev/null)" \
    || fail "remote-iron-cap-sweep PROBLEM/TICKDUMP dry-run failed"
printf '%s\n' "$prob_make_out" | grep -Eq -- '--problem iron_mini' \
    || fail "make must forward IRON_SWEEP_PROBLEM to the sweep"
printf '%s\n' "$prob_make_out" | grep -Eq -- '--tickdump' \
    || fail "make must forward IRON_SWEEP_TICKDUMP to the sweep"
if printf '%s\n' "$make_out" | grep -Eq -- '--tickdump'; then
    fail "default make must NOT enable tickdump (10k iron stays score-build)"
fi
if printf '%s\n' "$make_out" | grep -Eq -- '--problem iron_mini'; then
    fail "default make must NOT override the problem (stays iron_harvest 10k)"
fi

echo "iron_cap_sweep_guard_test: ok"
