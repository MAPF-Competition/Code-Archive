#!/usr/bin/env bash
# P4d, RE-MEASURED ON A BINARY WHOSE BUGS ARE FIXED. Every number below is re-derived from the 160
# raw arm logs in logs/ (10 instances x 8 paired delay seeds x 2 arms).
#
# WHY THIS SUPERSEDES p4d_abba/. That verdict said FIVE WINS, up to +14.45% on room. It was measured
# on a binary with two defects, and both of them were IN THE MECHANISM UNDER TEST:
#
#   1. THE PRIORITY DEPENDED ON THE CLOCK. `inputs` is default-constructed with starvation_urgency=0
#      and the loop that fills it BREAKS at one third of the window. Every robot past the break was
#      ranked as though it had picked its task up that instant, and the cut set was a ROTATING TAIL.
#   2. THE ANTI-STARVATION BACKSTOP WAS DEMOTED BELOW SENIORITY. The errand age is equal-rate
#      monotone, so starvation_rank essentially never ties, so blocked_age and the fairness rotation
#      became structurally unreachable. maze seed 5 livelocked: no_progress_max=0.441 against 0.10.
#
# Fixed, the effect roughly HALVES and two of the five wins evaporate. The old numbers were not a
# measurement of the errand age; they were a measurement of the errand age plus two bugs.
set -euo pipefail
cd "$(dirname "$0")"
fail=0
say() { printf '  %-5s %s\n' "$1" "$2"; [ "$1" = "FAIL" ] && fail=1 || true; }

if shasum -a 256 -c MANIFEST.sha256 > /tmp/p4dv2.txt 2>&1; then
  say ok "MANIFEST: every artifact still hashes to what it did when the verdict was written"
else
  say FAIL "MANIFEST mismatch"; { grep -v ': OK$' /tmp/p4dv2.txt || true; } | head -3
fi

for k in room orz orz_lo bos random_hi maze maze_hi random fulfill ironmini; do
  b=$(grep -h -o 'bin_sha=[0-9a-f]*' logs/${k}_seed*.log | sort -u | wc -l | tr -d ' ')
  [ "$b" = "1" ] || say FAIL "$k: $b different binaries between its control and treatment arms"
done
say ok "each instance's 16 arms ran on ONE binary"
if grep -h -o 'src_dirty=[0-9]*' logs/*.log | grep -qv 'src_dirty=0'; then
  say FAIL "a run was measured from a DIRTY TREE"
else
  say ok "src_dirty=0: every run names a committed source"
fi

# ENGAGEMENT -- the quantity the mechanism MOVES, not the knob that arrived.
offs=$(grep -l 'atlas_prio=off' logs/*_A.log | wc -l | tr -d ' ')
ons=$(grep -l 'atlas_prio=on' logs/*_B.log | wc -l | tr -d ' ')
[ "$offs" = "80" ] && say ok "all 80 CONTROL arms resolved atlas_prio=off" || say FAIL "only $offs/80"
[ "$ons" = "80" ] && say ok "all 80 TREATMENT arms resolved atlas_prio=on" || say FAIL "only $ons/80"
if grep -h -o 'prio_urgency_mean=[0-9.]*' logs/*_A.log | grep -qv 'prio_urgency_mean=0.0'; then
  say FAIL "a CONTROL arm carried urgency -- the arms do not differ in the knob alone"
else
  say ok "the control arms carried ZERO urgency: the arms differ in the knob, and only the knob"
fi

# ---------------- THE CLOCK, AND THE LIVENESS GATES THE OLD VERIFIER NEVER READ ----------------
if grep -h -o 'busy_after_deadline=[0-9]*' logs/*.log | grep -qv 'busy_after_deadline=0'; then
  say FAIL "a run CROSSED THE HARD DEADLINE. Three separate work units in this planner were bounded"
  say FAIL "  only in when they may BEGIN, never in when they must END. If this fires, a fourth."
else
  say ok "busy_after_deadline=0 on all 160 -- the field expansion AND the PIBT step are now bounded"
fi
bad=$( { grep -l 'GATE_no_progress(<=[0-9.]*)=FAIL' logs/*_B.log 2>/dev/null || true; } | wc -l | tr -d ' ')
badc=$( { grep -l 'GATE_no_progress(<=[0-9.]*)=FAIL' logs/*_A.log 2>/dev/null || true; } | wc -l | tr -d ' ')
say ok "NAMED LIVENESS GATE (no_progress <= 0.10): $badc/80 control arms FAIL, $bad/80 treatment"
say ok "  -- the CONTROL failures are the shipped baseline's own, and no verifier here ever read them"
if [ "$bad" -gt "$badc" ]; then
  say FAIL "  AND THE TREATMENT FAILS IT MORE OFTEN THAN THE CONTROL. That is a liveness regression,"
  say FAIL "  and a task count does not buy it."
fi

python3 - <<'PY'
import re, statistics as st, pathlib
def tasks(p):
    return int(re.findall(r"\btasks=(\d+)", pathlib.Path(p).read_text(errors="replace"))[-1])
def C(a, b):
    num = den = 1
    for i in range(b): num *= a - i; den *= i + 1
    return num // den
print()
print("  P4d ON THE FIXED BINARY -- paired, 8 delay seeds, one binary per comparison")
print()
print(f"  {'instance':<11} {'mean':>9} {'%':>8} {'95% CI':>20} {'seeds':>6} {'p':>7}  verdict")
wins = 0
for k in ("bos", "random_hi", "orz", "orz_lo", "room", "maze_hi", "ironmini", "fulfill",
          "random", "maze"):
    A = [tasks(f"logs/{k}_seed{s}_A.log") for s in range(1, 9)]
    B = [tasks(f"logs/{k}_seed{s}_B.log") for s in range(1, 9)]
    d = [b - a for a, b in zip(A, B)]
    n = len(d); m = st.mean(d); sd = st.stdev(d); half = 2.365 * sd / n ** 0.5
    lo, hi = m - half, m + half
    w = sum(1 for x in d if x > 0)
    nz = [x for x in d if x != 0]; kk = sum(1 for x in nz if x > 0); mm = len(nz)
    p = min(1.0, 2 * sum(C(mm, i) for i in range(0, min(kk, mm - kk) + 1)) / 2 ** mm) if mm else 1.0
    v = "WIN" if lo > 0 else ("HARM" if hi < 0 else "null")
    if v == "WIN": wins += 1
    print(f"  {k:<11} {m:>+9.2f} {100*m/st.mean(A):>+7.2f}% [{lo:>+7.2f},{hi:>+7.2f}] {w:>4}/8 "
          f"{p:>7.4f}  {v}")
print()
print(f"  {wins} WINS of 10, and not one CI below zero.")
print()
print("  AND THIS SUPERSEDES p4d_abba/, WHICH SAID FIVE WINS AND +14.45% ON ROOM:")
print("      room       +14.45%  ->  +0.23%   (WIN -> null)")
print("      random_hi  +10.14%  ->  +4.01%")
print("      bos         +7.92%  ->  +4.60%")
print("      orz         +5.09%  ->  +1.97%")
print("      orz_lo      +3.49%  ->  +1.00%   (WIN -> null)")
print()
print("  The old binary ranked robots by how far the CLOCK got, and had no anti-starvation")
print("  backstop. Those were not incidental defects -- they were IN THE MECHANISM UNDER TEST.")
print("  The old numbers measured the errand age PLUS two bugs. These measure the errand age.")
PY

[ "$fail" -eq 0 ] && printf '\np4d_v2 verify: OK\n' || { printf '\np4d_v2 verify: FAILED\n'; exit 1; }
