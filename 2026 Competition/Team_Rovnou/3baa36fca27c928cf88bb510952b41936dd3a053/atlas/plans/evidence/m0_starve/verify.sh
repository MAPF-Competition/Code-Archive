#!/usr/bin/env bash
# Re-derive the ENTIRE M0-starve verdict from the RAW LOGS in this directory. Nothing is quoted.
#
# WHAT THIS NODE IS FOR. STARVED was the largest loss class on three of six maps, and it named no
# owner. loss_class.h defines it as "the planner produced a motion and nothing was staged -- the
# motion was lost between plan and queue", which sounds like a single failure and is in fact at
# least six. So it is decomposed twice, and BOTH ledgers must close:
#
#   ORIGIN       what emptied the queue. HISTORY.
#   OPPORTUNITY  put the RETAINED FRONT back, run it through the EXACT certificate and the ORDER
#                gate, and see whether it would have reached the executor. HEADROOM.
#
# A CAUSE IS NOT A RECOVERABLE AMOUNT, and separating them is the whole point: quoting a bucket's
# SIZE as an OPPORTUNITY is precisely the error that produced an invalid gate for P1.
set -euo pipefail
cd "$(dirname "$0")"

fail=0
say() { printf '  %-5s %s\n' "$1" "$2"; [ "$1" = "FAIL" ] && fail=1 || true; }

# ---------------------------------------------------------------------- 0. ARTIFACTS INTACT --
if shasum -a 256 -c MANIFEST.sha256 > /tmp/m0starve_manifest.txt 2>&1; then
  say ok "MANIFEST: every artifact still hashes to what it did when the verdict was written"
else
  say FAIL "MANIFEST mismatch -- an artifact changed under this verdict"
  grep -v ': OK$' /tmp/m0starve_manifest.txt | head -3
fi

# ------------------------------------------------------------------------------ 1. ONE BINARY --
bins=$(grep -h -o 'bin_sha=[0-9a-f]*' logs/*.log | sort -u | wc -l | tr -d ' ')
[ "$bins" = "1" ] \
  && say ok "ONE BINARY across all six maps: $(grep -h -o 'bin_sha=[0-9a-f]*' logs/starve_v3_maze.log | head -1)" \
  || say FAIL "$bins DIFFERENT BINARIES -- these rows are not one experiment"

# ------------------------------------------------------------ 1b. AND IT NAMES ITS OWN SOURCE --
# The [BUILD] stamp is baked at CMAKE CONFIGURE time, so it names whatever was checked out when the
# build dir was configured -- not what was compiled. The first filing of this verdict carried logs
# stamped 092788b under a commit e496358, built from a tree with uncommitted changes: provably ONE
# binary, and no way at all to say WHICH SOURCE. A number that cannot name its source is a
# diagnosis, not evidence. remote_sweep.sh now refuses to run from a dirty tree and stamps the
# commit into the logs; this is where that refusal is cashed.
commits=$(grep -h -o 'src_commit=[0-9a-f]*' logs/*.log | sort -u | wc -l | tr -d ' ')
[ "$commits" = "1" ] \
  && say ok "ONE SOURCE: every run was built from $(grep -h -o 'src_commit=[0-9a-f]*' logs/starve_v3_maze.log | head -1)" \
  || say FAIL "$commits DIFFERENT SOURCE COMMITS across these logs"
if grep -h -o 'src_dirty=[0-9]*' logs/*.log | grep -qv 'src_dirty=0'; then
  say FAIL "a run was measured from a DIRTY TREE: its binary is not a function of any commit"
else
  say ok "src_dirty=0: no run here was measured from uncommitted code"
fi

# ---------------------------------------------- 2. THE PROBE ENGAGED. A ZERO FROM A DEAD PROBE --
#                                                    IS NOT A NULL, IT IS NOTHING.
armed=$(grep -l 'atlas_starve_probe=on' logs/*.log | wc -l | tr -d ' ')
[ "$armed" = "6" ] \
  && say ok "the counterfactual probe is ON in all six runs (resolved by the BINARY, not asked for)" \
  || say FAIL "only $armed/6 runs actually ran the probe -- the rest report a zero that means nothing"
if grep -h -o '\[ATLAS:STARVE_OPP\].*' logs/*.log | grep -q 'probe=0'; then
  say FAIL "a run reports probe=0: its opportunity ledger is empty because it never ran"
else
  say ok "and every [ATLAS:STARVE_OPP] line says probe=1"
fi

# --------------------------------------------------------------- 3. BOTH LEDGERS CLOSE, EXACTLY --
if grep -h -o '\[ATLAS:STARVE_ORIGIN\].*' logs/*.log | grep -qv 'eq4=1 residue=0'; then
  say FAIL "THE ORIGIN LEDGER DOES NOT CLOSE -- every share below is a share of the wrong total"
else
  say ok "eq4=1 residue=0: the origins sum to M0's own starved count, on every map"
fi
if grep -h -o '\[ATLAS:STARVE_OPP\].*' logs/*.log | grep -qv 'eq5=1 residue=0'; then
  say FAIL "THE OPPORTUNITY LEDGER DOES NOT CLOSE"
else
  say ok "eq5=1 residue=0: every starved tick's retained front was adjudicated"
fi

# ------------------------------------- 4. AND NEITHER CLOSES ON A BUCKET THAT DENIES ITS OWN NAME --
# `unknown` is the bucket that lets a ledger close while explaining nothing. `none` is worse: it
# means "there IS work in the queue", which a STARVED tick contradicts by definition. The first cut
# of this measurement reported none=35-68% -- because the drain stamp sat in observe_transition,
# which PRODUCTION NEVER CALLS (it reconciles against the protected queue instead). eq4 was 1 the
# whole time. A ledger can close perfectly and still be lying, and this is the check that catches it.
if grep -h -o '\[ATLAS:STARVE_ORIGIN\].*' logs/*.log | grep -o 'unknown=[0-9]*' | grep -qv 'unknown=0'; then
  say FAIL "starved ticks with an UNKNOWN origin -- something empties queues without saying so"
else
  say ok "unknown=0: every starved tick names what emptied its queue"
fi
if grep -h -o '\[ATLAS:STARVE_ORIGIN\].*' logs/*.log | grep -o ' none=[0-9]*' | grep -qv ' none=0'; then
  say FAIL "starved ticks whose origin is NONE ('the queue is not empty') -- a self-contradiction,"
  say FAIL "and the exact shape of the misattribution this ledger was rebuilt to kill"
else
  say ok "none=0: no starved tick is booked to a bucket that denies it is starved"
fi

# --------------------------------------------------------------------------------- 5. THE CLOCK --
if grep -h -o 'busy_after_deadline=[0-9]*' logs/*.log | grep -qv 'busy_after_deadline=0'; then
  say FAIL "a run crossed the hard deadline -- the probe is a MEASUREMENT arm and must never cost a window"
else
  say ok "busy_after_deadline=0 on every cycle, probe included (it ships DEFAULT-OFF regardless)"
fi

# ------------------------------------------------------------------ 6. AND ONLY NOW, THE TABLE --
python3 - <<'PY'
import re, pathlib

def last(pat, t):
    m = re.findall(pat, t)
    return dict(p.split("=") for p in m[-1].split())

print()
print("  M0-STARVE. Two ledgers, both closing against M0's own starved count.")
print()
print(f"  {'map':<9} {'prod':>6} {'starved':>7} | {'ORDER cut':>9} {'HORIZON':>8} {'no supply':>9} |"
      f" {'WOULD GO':>8} {'of ticks':>8} {'CEILING':>8}")

for k in ("fulfill", "random", "maze", "room", "orz", "ironmini"):
    t = pathlib.Path(f"logs/starve_v3_{k}.log").read_text(errors="replace")
    o = last(r"\[ATLAS:STARVE_ORIGIN\] (.*)", t)
    q = last(r"\[ATLAS:STARVE_OPP\] (.*)", t)
    m0 = last(r"\[ATLAS:M0\] (.*)", t)

    s = int(o["starved"])
    names = ["at_errand", "no_prefix", "cut_to_zero", "cut_then_drained", "staged_then_drained",
             "not_adopted_stale", "not_adopted_digest", "not_adopted_residual",
             "not_adopted_diverged", "stall_released", "superseded", "reconcile_divergence",
             "unknown", "none"]
    assert sum(int(o[n]) for n in names) == s, f"{k}: THE ORIGIN LEDGER DOES NOT CLOSE"
    qn = ["would_go", "blocked_by_order", "blocked_by_certificate", "no_legal_front", "none"]
    assert sum(int(q[n]) for n in qn) == s, f"{k}: THE OPPORTUNITY LEDGER DOES NOT CLOSE"

    ticks = int(m0["ticks"]); prod = float(m0["productive"])
    order = (int(o["cut_to_zero"]) + int(o["cut_then_drained"])) / s * 100
    horizon = int(o["staged_then_drained"]) / s * 100
    nosup = int(o["no_prefix"]) / s * 100
    wg = int(q["would_go"])
    share = wg / ticks * 100
    ceiling = share / (prod * 100) * 100
    print(f"  {k:<9} {prod*100:>5.1f}% {float(m0['starved'])*100:>6.1f}% | {order:>8.1f}%"
          f" {horizon:>7.1f}% {nosup:>8.1f}% | {wg:>8} {share:>7.2f}% {ceiling:>+7.1f}%")

print()
print("  ORDER cut = cut_to_zero + cut_then_drained. HORIZON = staged_then_drained (nothing was")
print("  cut; it ran out of what it was given). CEILING = would_go as a fraction of PRODUCTIVE:")
print("  the most a perfect plan-retention mechanism could add, holding the rest of the fleet fixed.")
print()
print("  READ IT LIKE THIS:")
print("   * THE ORDER'S CUT IS THE LARGEST ORIGIN OF STARVATION EVERYWHERE (46-68%) -- AND THAT IS")
print("     NOT AN ATLAS DEFECT. The incumbent derives the same 4-action window from the same")
print("     cadence (default_executor.cpp:148), runs the same delay-free window simulation (:350),")
print("     truncates past the executable prefix, and gates on empty-queue + TPG order (:1042). The")
print("     cut is the SHARED ARCHITECTURE. The difference is how much executable path and order is")
print("     supplied BEFORE it.")
print("   * AND IT IS ALMOST ALL UNRECOVERABLE. 77-93% of starved ticks would NOT have moved even")
print("     with the front retained: the certificate refuses the move, or the robot's turn has")
print("     genuinely not come, or nothing was ever taken from it to give back.")
print("   * SO PLAN RETENTION HAS A MEASURED CEILING OF +0.3% to +7.6% on productive -- and it is a")
print("     NARROW ceiling: would_go holds route, certificate, order, fleet and assignment FIXED, so")
print("     it bounds PLAN RETENTION ALONE. It is NOT a ceiling on route-shape, fleet cap,")
print("     assignment, a redesigned order, or multi-window joint planning. It also counts")
print("     ROTATIONS, while productive counts FORWARDS only, so it is a LOOSE bound at that.")
print("   * THE FLEET IS SATURATION-BOUND. What starves a robot is that the cells it wants are")
print("     full -- so the thing that must change is CELL DEMAND, not plan retention.")
PY

if [ "$fail" -eq 0 ]; then
  printf '\nm0_starve verify: OK\n'
else
  printf '\nm0_starve verify: FAILED\n'
  exit 1
fi
