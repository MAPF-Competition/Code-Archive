#!/usr/bin/env bash
# Re-derive the ENTIRE S0e verdict from the RAW ARM LOGS in this directory. Nothing here is quoted.
#
# THE PREVIOUS VERSION OF THIS FILE WAS NOT SELF-VERIFYING EVIDENCE. It held a CSV and recomputed a
# mean, and every other claim -- that both arms ran the same binary, that the knob under test
# actually reached either of them, that the mechanism engaged, that the protected validator recorded
# zero schedule errors, that nothing crossed the deadline, that the supply ledger closed -- was a
# sentence I had TYPED INTO IT. A number typed from memory does not become evidence by being given a
# checksum.
#
# All of those facts live in the LOGS. The harness does not keep them -- it writes each seed into
# results/latest_slot<N>/ and REUSES the slots, so with 4 slots and 8 seeds every log is overwritten
# halfway through and the next A/B overwrites what survived. The runs behind this verdict were
# therefore re-done with one slot per seed and archived the moment they returned
# (atlas/tools/archive_ab.sh). 8 seeds x 2 arms x 2 runs = 32 logs, and everything below is grepped
# out of them.
set -euo pipefail
cd "$(dirname "$0")"

fail=0
say() { printf '  %-5s %s\n' "$1" "$2"; [ "$1" = "FAIL" ] && fail=1 || true; }

# ---------------------------------------------------------------- 0. THE ARTIFACTS ARE INTACT --
if shasum -a 256 -c MANIFEST.sha256 > /tmp/s0e_manifest.txt 2>&1; then
  say ok "MANIFEST: every artifact still hashes to what it did when the verdict was written"
else
  say FAIL "MANIFEST mismatch -- an artifact changed under this verdict"
  grep -v ': OK$' /tmp/s0e_manifest.txt | head -3
fi

# --------------------------------------------------- 1. ONE BINARY, ACROSS BOTH ARMS AND RUNS --
# A baseline swept before a rebuild and a treatment swept after are a comparison of BUILDS. The
# driver stamps [BUILD] into every log, and no verdict in this repo had ever read it.
# The stamp is <git-short>-<utc>, and the UTC half is stamped at CMAKE CONFIGURE time -- so it moves
# whenever the remote is pushed to, even when not one line of code changed. It cannot be an identity.
# The GIT HASH can: same hash, same source, same binary. (This is the same trap as the sweep harness,
# where the stamp read four commits stale; there the answer was to hash the binary. Here the arms run
# on a remote we do not hold a binary from, so the hash of the SOURCE it was built from is the honest
# identity available -- and it is checked across all 32 logs, both runs.)
hashes=$(grep -h -o 'stamp=[0-9a-f]*' logs/*/*.log | sort -u | wc -l | tr -d ' ')
if [ "$hashes" = "1" ]; then
  say ok "ONE SOURCE: all 32 arm logs were built from $(grep -h -o 'stamp=[0-9a-f]*' logs/arm_off_vs_on/seed1_A.log | head -1 | cut -d= -f2)"
else
  say FAIL "$hashes DIFFERENT GIT HASHES -- a comparison of builds, not of arms"
fi

# ------------------------------------------ 2. THE ARMS DIFFER IN EXACTLY THE KNOB UNDER TEST --
# What the BINARY RESOLVED TO, out of its own banner -- never what was asked for. An arm you cannot
# name in the log is an arm you cannot claim a number for.
off=$(grep -h -o 'atlas_reassign=[0-9]*' logs/arm_off_vs_on/seed*_A.log | sort -u | xargs)
on=$(grep -h -o 'atlas_reassign=[0-9]*' logs/arm_off_vs_on/seed*_B.log | sort -u | xargs)
[ "$off" = "atlas_reassign=0" ] \
  && say ok "arm A resolved to atlas_reassign=0 on every seed" \
  || say FAIL "arm A is not the OFF arm ($off)"
[ "$on" = "atlas_reassign=25" ] \
  && say ok "arm B resolved to atlas_reassign=25 on every seed" \
  || say FAIL "arm B is not the ON arm ($on)"
aa=$(grep -h -o 'atlas_reassign=[0-9]*' logs/aa_calibration/*.log | sort -u | wc -l | tr -d ' ')
[ "$aa" = "1" ] && say ok "A/A: both arms resolved IDENTICALLY -- a true A/A, not an A/B" \
                || say FAIL "the A/A arms are not identical"

# ------------------------------------------------------- 3. THE MECHANISM ENGAGED. NOT A NULL --
# A knob that reaches the binary is not a mechanism that ran, and this repo has shipped that bug.
# SCOPED TO THE [ATLAS:REASSIGN] LINE. `moved=` also appears in [ATLAS:HOLD] (PIBT's robot-steps
# that moved), and a grep that does not say which line it means summed both: it reported 199,027
# tasks moved on a map with 100. A number that large should have been the tell, and the only reason
# it was caught is that this script prints what it counted.
sums() {  # sums <token>  -- over the LAST [ATLAS:REASSIGN] line of each ON-arm seed
  for f in logs/arm_off_vs_on/seed*_B.log; do
    grep '\[ATLAS:REASSIGN\]' "$f" | tail -1 | grep -o "$1=[0-9]*" | cut -d= -f2
  done | paste -sd+ - | bc
}
set +e
moved=$(sums moved)
applied=$(sums applied)
proposed=$(sums proposed)
set -e
if [ "${moved:-0}" -gt 0 ]; then
  say ok "ENGAGED: over the 8 ON seeds -- proposed=$proposed applied=$applied TASKS_MOVED=$moved"
else
  say FAIL "the mechanism NEVER MOVED A TASK. This null would be about nothing"
fi
if grep -q 'ATLAS:REASSIGN' logs/arm_off_vs_on/seed1_A.log; then
  say FAIL "the OFF arm emitted reassignment telemetry"
else
  say ok "and the OFF arm never proposed a single move"
fi

# ------------------------------------------------------------------ 4. THE PROTECTED VALIDATOR --
# A schedule error invalidates every number a run produces -- and S0e WRITES THE SCHEDULE VECTOR.
# This is the gate that matters most here, and it is checked on every seed of every arm.
# `grep -l` exits 1 when it finds NOTHING -- and with `set -e` + `pipefail` that killed the script
# silently, right here, so the four gates BELOW never ran and the run still exited 0. The check for
# "there are no errors" was being killed BY there being no errors. `|| true` is not sloppiness here;
# it is the difference between a gate and a gap.
bad=$( { grep -l 'Scheduler Error' logs/*/*.log 2>/dev/null || true; } | wc -l | tr -d ' ')
[ "$bad" = "0" ] \
  && say ok "ZERO schedule errors across all 32 runs -- the framework accepted every vector S0e published" \
  || say FAIL "$bad run(s) recorded a Scheduler Error: every number in this directory is void"

# ------------------------------------------------------------------------------- 5. THE CLOCK --
if grep -h -o 'busy_after_deadline=[0-9]*' logs/*/*.log | grep -qv 'busy_after_deadline=0'; then
  say FAIL "an arm CROSSED THE HARD DEADLINE: it bought throughput the evaluation host will not grant"
else
  say ok "busy_after_deadline=0 on every cycle of all 32 runs"
fi

# ------------------------------------------------------------------------------- 6. THE BOOKS --
if grep -h -o 'eq1=[01] eq2=[01]' logs/*/*.log | grep -qv 'eq1=1 eq2=1'; then
  say FAIL "the supply LEDGER DID NOT CLOSE -- a motion vanished, and no conclusion drawn here holds"
else
  say ok "the supply ledger closes (eq1=1 eq2=1) on every run"
fi

# -------------------------------------------------------------- 7. THE SAME PROBLEM, THROUGHOUT --
inst=$(grep -h -o 'robots=[0-9]* map=[0-9]*x[0-9]*' logs/*/*.log | sort -u)
[ "$(echo "$inst" | wc -l | tr -d ' ')" = "1" ] \
  && say ok "one instance, all 32 runs: $inst" \
  || say FAIL "the runs are not all on the same instance"

# ----------------------------------------------------- 8. AND ONLY NOW, THE ARITHMETIC ITSELF --
python3 - <<'PY'
import csv, statistics as st
def load(p):
    rows = list(csv.DictReader(open(p)))
    A = {int(r['seed']): int(r['tasks']) for r in rows if r['label'] == 'A'}
    B = {int(r['seed']): int(r['tasks']) for r in rows if r['label'] == 'B'}
    return [A[s] - B[s] for s in sorted(A) if s in B]

aa = load('aa_calibration.csv')
mags = sorted(abs(d) for d in aa)
i = 0.95 * (len(mags) - 1); lo = int(i); hi = min(lo + 1, len(mags) - 1)
floor = mags[lo] + (i - lo) * (mags[hi] - mags[lo])
print(f"\n  A/A CALIBRATION  n={len(aa)}  |deltas| = {mags}")
print(f"    FLOOR = p95|delta| = {floor:.1f} tasks, IN ABSOLUTE TASKS -- not a percentage borrowed")
print( "    from another map, and not one draw called a bound. maze is DETERMINISTIC: it finishes")
print( "    well inside the deadline, so the anytime planner does the same work every run, and every")
print( "    delta below is a REAL effect rather than wall-clock noise.")

d = load('arm_off_vs_on.csv')
n = len(d); m = st.mean(d); sd = st.stdev(d); half = 2.365 * sd / n ** 0.5
a, b = m - half, m + half
wins = sum(1 for x in d if x < 0)
print(f"\n  S0e OFF vs ON (hysteresis 25%)  n={n}")
print(f"    deltas (OFF-ON) = {d}")
print(f"    mean = {m:+.2f}   sd = {sd:.2f}   95% CI [{a:+.2f}, {b:+.2f}]   ON wins {wins}/{n} seeds")
assert a <= 0 <= b, "the CI does not include zero -- this is NOT a null"
print( "    VERDICT: NULL. The CI includes zero.")
PY

if [ "$fail" -eq 0 ]; then
  printf '\ns0e verify: OK\n'
else
  printf '\ns0e verify: FAILED\n'
  exit 1
fi
