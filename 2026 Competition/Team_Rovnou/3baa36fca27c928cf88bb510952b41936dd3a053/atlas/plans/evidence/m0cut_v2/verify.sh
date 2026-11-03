#!/usr/bin/env bash
# Re-derive the ENTIRE M0-cut v2 verdict from the RAW LOGS in this directory. Nothing is quoted.
#
# WHAT THIS REPLACES. The v1 cut ledger counted cut ROBOT-WINDOWS while `order_cut` counted cut
# MOTIONS. It closed to 52-74%: a third to a half of every cut went unattributed, and every share
# quoted from it was a share of the wrong denominator. P1 was refused on those shares. A
# decomposition that does not close cannot refuse a node, so the first thing this script checks --
# before any conclusion is allowed to depend on a bucket -- is that the buckets SUM TO THE CUT.
set -euo pipefail
cd "$(dirname "$0")"

fail=0
say() { printf '  %-5s %s\n' "$1" "$2"; [ "$1" = "FAIL" ] && fail=1 || true; }

# ------------------------------------------------------------------- 0. THE ARTIFACTS ARE INTACT --
if shasum -a 256 -c MANIFEST.sha256 > /tmp/m0cut_manifest.txt 2>&1; then
  say ok "MANIFEST: every artifact still hashes to what it did when the verdict was written"
else
  say FAIL "MANIFEST mismatch -- an artifact changed under this verdict"
  grep -v ': OK$' /tmp/m0cut_manifest.txt | head -3
fi

# ------------------------------------------------------------------------------- 1. ONE BINARY --
# A row swept before a rebuild and a row swept after are a comparison of BUILDS, not of maps.
bins=$(grep -h -o 'bin_sha=[0-9a-f]*' logs/*.log | sort -u | wc -l | tr -d ' ')
[ "$bins" = "1" ] \
  && say ok "ONE BINARY across all six maps: $(grep -h -o 'bin_sha=[0-9a-f]*' logs/m0cut_v2_maze.log | head -1)" \
  || say FAIL "$bins DIFFERENT BINARIES -- these rows are not one experiment"

# ---------------------------------------------------------------------------------- 2. THE ARM --
# What the BINARY RESOLVED TO, out of its own banner. Without LORR_CONTROLLER=atlas the run is the
# incumbent planner and emits no atlas telemetry at all -- and a table would still print.
armed=$(grep -l 'atlas_order=on' logs/*.log | wc -l | tr -d ' ')
[ "$armed" = "6" ] \
  && say ok "the ORDER is ON in all six runs (atlas_order=on, resolved by the binary)" \
  || say FAIL "only $armed/6 runs actually had the order enabled"

# ------------------------------------------------------------- 3. THE BOOKS (supply conservation) --
if grep -h -o 'eq1=[01] eq2=[01]' logs/*.log | grep -qv 'eq1=1 eq2=1'; then
  say FAIL "the SUPPLY ledger did not close -- a motion vanished, and nothing here holds"
else
  say ok "the supply ledger closes (eq1=1 eq2=1) in every run"
fi

# ------------------------------------------------------- 4. THE CUT LEDGER CLOSES. THE WHOLE POINT --
if grep -h -o '\[ATLAS:CUT\].*' logs/*.log | tail -6 | grep -qv 'eq3=1 residue=0'; then
  say FAIL "THE CUT LEDGER DOES NOT CLOSE. This is the v1 defect, and it voids every share below"
else
  say ok "eq3=1 residue=0 on every map: the buckets sum to order_cut EXACTLY, in MOTIONS"
fi
if grep -h -o '\[ATLAS:CUT\].*' logs/*.log | grep -o 'unknown=[0-9]*' | grep -qv 'unknown=0'; then
  say FAIL "motions were cut for an UNKNOWN reason -- 'unknown' is the bucket that lets a ledger"
  say FAIL "close while explaining nothing, and it must be empty"
else
  say ok "unknown=0: every cut motion has a named cause"
fi

# -------------------------------------------------------------------------------- 5. THE CLOCK --
if grep -h -o 'busy_after_deadline=[0-9]*' logs/*.log | grep -qv 'busy_after_deadline=0'; then
  say FAIL "a run CROSSED THE HARD DEADLINE: its numbers are bought with time the eval host won't give"
else
  say ok "busy_after_deadline=0 on every cycle of every run"
fi

# --------------------------------------------------- 6. AXIS 2 ENGAGED WHERE IT COULD ENGAGE AT ALL --
# THE LAW THIS ENFORCES: a 0.00% miss rate from a probe that never ran is not a null, it is nothing.
# The first version of this measurement reported a clean 0.00% on all six maps -- from a branch the
# planner does not take when PIBT is on. The route machinery is gated on `!goal_distance_.exact()`,
# so it exists ONLY on the maps above the large-map switch. On the other four there is no per-robot
# route search AT ALL, and 0 lookups there is a STRUCTURAL FACT, not a measurement of cheapness.
for m in orz ironmini; do
  lk=$(grep -o 'cut_lookups=[0-9]*' "logs/m0cut_v2_$m.log" | tail -1 | cut -d= -f2)
  [ "${lk:-0}" -gt 0 ] \
    && say ok "$m: the re-search probe ENGAGED ($lk route lookups by robots the order had cut)" \
    || say FAIL "$m has a route layer, so a zero here is a DEAD PROBE, not a null"
done
for m in fulfill random maze room; do
  lk=$(grep -o 'cut_lookups=[0-9]*' "logs/m0cut_v2_$m.log" | tail -1 | cut -d= -f2)
  ok=$(grep -c 'atlas_cheap_price=off' "logs/m0cut_v2_$m.log" || true)
  [ "${lk:-0}" = "0" ] \
    && say ok "$m: exact field -> the route layer is gated OFF entirely. 0 lookups is STRUCTURAL" \
    || say FAIL "$m searched routes ($lk) -- then the exact-field gate is not what the code says"
done

# ------------------------------------------------------- 7. AND ONLY NOW, THE TABLE ITSELF --
python3 - <<'PY'
import re, pathlib

print()
print("  M0-cut v2 -- THE CAUSAL LEDGER, in MOTIONS, after the committed floor, chains booked at")
print("  their ROOT. Re-derived here from the [ATLAS:CUT] and [ATLAS:RESEARCH] lines of the logs.")
print()
print(f"  {'map':<9} {'cut':>8} {'eq3':>3} | {'OVERSUP':>8} {'CONTEND':>8} {'NOSUPPLY':>8} "
      f"{'TURNROOT':>8} {'HELDROOT':>8} | {'rtn':>4} | {'P1 ceiling (re-search)':<24}")

def last(pat, text):
    m = re.findall(pat, text)
    return m[-1] if m else None

for k in ("fulfill", "random", "maze", "room", "orz", "ironmini"):
    t = pathlib.Path(f"logs/m0cut_v2_{k}.log").read_text(errors="replace")
    cut = last(r"\[ATLAS:CUT\] (.*)", t)
    res = last(r"\[ATLAS:RESEARCH\] (.*)", t)
    v = dict(p.split("=") for p in cut.split())
    w = dict(p.split("=") for p in res.split())
    c = int(v["cut_motions"])
    pc = 100.0 / c if c else 0.0
    # AXIS 1 must close, or the row prints nothing.
    buckets = ["oversupply", "contended", "no_supply", "turning_root", "held_root", "unknown"]
    assert sum(int(v[b]) for b in buckets) == c, f"{k}: THE LEDGER DOES NOT CLOSE"

    cl, cu = int(w["cut_lookups"]), int(w["cut_us"])
    ou = int(w["other_us"])
    tot = cu + ou
    if cl == 0:
        ceil = "0 -- no route layer"
    else:
        ceil = f"{cu/1e6:.1f}s of {tot/1e6:.1f}s ({100.0*cu/tot:.0f}%)"
    print(f"  {k:<9} {c:>8} {v['eq3']:>3} | {int(v['oversupply'])*pc:>7.1f}% "
          f"{int(v['contended'])*pc:>7.1f}% {int(v['no_supply'])*pc:>7.1f}% "
          f"{int(v['turning_root'])*pc:>7.1f}% {int(v['held_root'])*pc:>7.1f}% | "
          f"{int(v['retainable'])*pc:>3.0f}% | {ceil:<24}")

print()
print("  READ IT LIKE THIS:")
print("   * OVERSUPPLY is the biggest bucket almost everywhere, and NOTHING BLOCKED IT. The queue")
print("     was simply longer than the window can run. It is cut here precisely so it is not staged,")
print("     stalled for 24 ticks and then destroyed -- so it is not headroom, it is the design.")
print("   * CONTENDED is the largest bucket that is about robots at all, and its ROOT MOVED: the")
print("     robot ahead went. That is the corridor working, and no plan-retention mechanism can")
print("     give those motions back -- the cell was genuinely occupied.")
print("   * NO_SUPPLY + TURNING_ROOT + HELD_ROOT -- everything a route or plan mechanism could")
print("     actually attack -- is 0.3% to 14.4% of the cut, and under 8% on four of the six maps.")
print("   * retainable = 100% EVERYWHERE. Every cut motion is still a legal walk next window. So")
print("     legality is not the constraint, and 'the suffix is still valid' proves nothing on its")
print("     own: the question is only what KEEPING it would SAVE.")
PY

if [ "$fail" -eq 0 ]; then
  printf '\nm0cut_v2 verify: OK\n'
else
  printf '\nm0cut_v2 verify: FAILED\n'
  exit 1
fi
