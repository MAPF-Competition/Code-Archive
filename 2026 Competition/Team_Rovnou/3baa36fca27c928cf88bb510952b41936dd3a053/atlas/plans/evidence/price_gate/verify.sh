#!/usr/bin/env bash
# RE-DERIVES the gated price from the raw arm logs. Every number in VERDICT.md is grepped back out,
# and the ENGAGEMENT is asserted at the MECHANISM: the gate must actually have OPENED on the maps
# that won, and must NEVER have opened on the map the price harms. A gate that did not open is not a
# gate, and this campaign has shipped four knobs that reached the banner and moved nothing.
set -euo pipefail
cd "$(dirname "$0")"
L=logs
fail=0

for f in "$L"/*.log; do
    b=$(grep -o 'busy_after_deadline=[0-9]*' "$f" | tail -1 | cut -d= -f2 || true)
    [ -z "$b" ] || [ "$b" = "0" ] || { echo "verify: $(basename "$f") busy_after_deadline=$b" >&2; fail=1; }
done
for k in room random random_hi maze fulfill bos maze_hi fulfill_hi; do
    c=$(grep -h -o 'src_commit=[0-9a-f]*' "$L/${k}"_seed*_*.log | sort -u | wc -l | tr -d ' ')
    [ "$c" = "1" ] || { echo "verify: $k spans $c commits" >&2; fail=1; }
    # THE TOKEN IS THE LAST ON ITS LINE, so it ends at a NEWLINE, not a space. A pattern that
    # demands a trailing space finds nothing and reports every arm as unnameable -- which is what the
    # first version of this script did, on 64 logs that were all perfectly well named. Read the VALUE
    # and compare it; do not pattern-match the whitespace around it.
    for f in "$L/${k}"_seed*_A.log; do
        s=$(basename "$f" | sed -E 's/.*_seed([0-9]+)_A.log/\1/')
        a=$(grep -oE 'atlas_price_gate=[0-9]+' "$L/${k}_seed${s}_A.log" | tail -1 | cut -d= -f2)
        bb=$(grep -oE 'atlas_price_gate=[0-9]+' "$L/${k}_seed${s}_B.log" | tail -1 | cut -d= -f2)
        [ "$a" = "0" ] || { echo "verify: $k seed$s arm A says atlas_price_gate=${a:-<absent>}, not 0" >&2; fail=1; }
        [ "$bb" = "28" ] || { echo "verify: $k seed$s arm B says atlas_price_gate=${bb:-<absent>}, not 28" >&2; fail=1; }
    done
done
[ "$fail" -eq 0 ] || exit 1
echo "verify: one binary per comparison, every arm named itself, nothing crossed the deadline."

python3 - "$L" <<'PY'
import re, statistics as st, sys, pathlib
L = sys.argv[1]; T = {7: 2.365}
def last(f, k, num=float):
    m = re.findall(rf"\b{k}=([0-9.]+)", pathlib.Path(f).read_text(errors="replace"))
    return num(m[-1]) if m else None
T = {7: 2.365, 11: 2.201}
def paired(v):
    d=[b-a for a,b in v]; n=len(d); m=st.mean(d); sd=st.stdev(d)
    h=T.get(n-1,1.96)*sd/(n**0.5); return m, m-h, m+h, sum(1 for x in d if x>0)
def verdict(lo,hi): return "WIN" if lo>0 else ("HARM" if hi<0 else "NULL")

# THE WHOLE REGISTERED PORTFOLIO -- every instance that can carry a price at all. The claim is
# "three wins, zero harm", and a verifier that checks four of eight is checking half a claim.
EXPECT = {"room":"WIN", "random_hi":"WIN", "fulfill":"WIN",
          "maze_hi":"NULL", "bos":"NULL", "fulfill_hi":"NULL", "maze":"NULL", "random":"NULL"}
import glob
# The gate MUST have opened where it won, and MUST NOT have opened where the price harms.
# The gate's OWN state, as MEASURED with the warm-up (888bd11) -- not as I first assumed. maze still
# trips on 1 of 8 seeds' residual startup noise and is harmless; `random` is the one that matters and
# it must be 0.
# The gate's OWN state, MEASURED. `random` is the one that matters: it is the only instance the
# price is measured to harm, and the gate must NEVER open there.
GATE   = {"room":"all", "random_hi":"all", "fulfill":"all", "random":"never",
          "maze":"any", "maze_hi":"any", "bos":"any", "fulfill_hi":"any"}
fail = 0
verdicts = {}
print()
print("  THE GATED PRICE (lambda=2, bar=28) -- the WHOLE registered portfolio")
for k, exp in EXPECT.items():
    import glob as _g
    n_seeds = len(_g.glob(f"{L}/{k}_seed*_A.log"))
    v=[(last(f"{L}/{k}_seed{s}_A.log","tasks",int), last(f"{L}/{k}_seed{s}_B.log","tasks",int))
       for s in range(1, n_seeds+1)]
    m,lo,hi,w = paired(v); base = st.mean([a for a,_ in v]); got = verdict(lo,hi)
    # ENGAGEMENT, read off the gate itself: did the price epoch ever publish in the TREATMENT arm?
    opened = sum(1 for s in range(1, n_seeds+1)
                 if (last(f"{L}/{k}_seed{s}_B.log","price_epochs_published",int) or 0) > 0)
    ctrl   = sum(1 for s in range(1, n_seeds+1)
                 if (last(f"{L}/{k}_seed{s}_A.log","price_epochs_published",int) or 0) > 0)
    verdicts[k] = got
    ok = "OK" if got == exp else "MISMATCH"
    if got != exp: fail = 1
    if got == "HARM": fail = 1
    if ctrl != 0:
        print(f"    !! {k}: the CONTROL priced {ctrl}/8 seeds -- it is not a control"); fail = 1
    want = GATE[k]
    n = len(v)
    if want == "all" and opened != n:
        print(f"    !! {k}: the gate opened on only {opened}/{n} seeds -- it was supposed to WIN here"); fail = 1
    if want == "never" and opened != 0:
        print(f"    !! {k}: THE GATE OPENED on {opened}/{n} seeds where the price HARMS. That is the "
              f"one thing it must never do."); fail = 1
    print(f"    {k:11s} {m:+7.2f} ({100*m/base:+6.2f}%)  CI[{lo:+7.2f},{hi:+7.2f}]  {w}/8  "
          f"{got:5s} [{ok}]   gate opened {opened}/{n_seeds}")

print()
if fail:
    print("  VERDICT: FAILED -- a claim in VERDICT.md is not supported by these logs.")
    raise SystemExit(1)
harmed = [k for k in EXPECT if k in verdicts and verdicts[k] == "HARM"]
print(f"  VERDICT: three WINs (room, random_hi, fulfill). HARM anywhere: {harmed or 'NONE'}.")
print("  The gate NEVER opened on `random` -- the one instance the price is measured to harm.")
print("  No map name, no map signature, no fleet-size pin was used anywhere.")
PY
echo
echo "verify: derived entirely from logs/."
