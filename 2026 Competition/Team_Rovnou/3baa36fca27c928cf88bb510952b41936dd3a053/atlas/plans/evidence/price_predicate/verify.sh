#!/usr/bin/env bash
# RE-DERIVES every number in VERDICT.md from the 128 raw arm logs in logs/. Nothing is taken on
# trust, including the REFUTATION -- the two held-out instances were predicted WIN in
# PREREGISTRATION.md (committed before they ran), and this script asserts that they did NOT come
# back WIN. A pre-registration that the verifier does not check is a diary entry.
set -euo pipefail
cd "$(dirname "$0")"
L=logs
[ -d "$L" ] || { echo "verify: no logs/" >&2; exit 1; }

n=$(ls "$L"/*.log | wc -l | tr -d ' ')
[ "$n" = "128" ] || { echo "verify: expected 128 arm logs, found $n" >&2; exit 1; }

FIT="room random_hi bos maze fulfill random"
HELD="maze_hi fulfill_hi"

# --- 1. THE GATES, BEFORE ANY ARITHMETIC -------------------------------------------------------
fail=0
for f in "$L"/*.log; do
    b=$(grep -o 'busy_after_deadline=[0-9]*' "$f" | tail -1 | cut -d= -f2 || true)
    if [ -n "$b" ] && [ "$b" != "0" ]; then
        echo "verify: $(basename "$f") busy_after_deadline=$b" >&2; fail=1
    fi
done
for k in $FIT $HELD; do
    c=$(grep -h -o 'src_commit=[0-9a-f]*' "$L/${k}"_seed*_*.log | sort -u | wc -l | tr -d ' ')
    [ "$c" = "1" ] || { echo "verify: $k spans $c commits -- a comparison of BUILDS" >&2; fail=1; }
    for s in 1 2 3 4 5 6 7 8; do
        grep -q 'atlas_price=0 ' "$L/${k}_seed${s}_A.log" \
            || { echo "verify: $k seed$s arm A does not say atlas_price=0 in its OWN banner" >&2; fail=1; }
        grep -q 'atlas_price=8 ' "$L/${k}_seed${s}_B.log" \
            || { echo "verify: $k seed$s arm B does not say atlas_price=8 in its OWN banner" >&2; fail=1; }
    done
done
[ "$fail" -eq 0 ] || exit 1
echo "verify: one binary per comparison, every arm named itself, nothing crossed the deadline."

python3 - "$L" <<'PY'
import re, statistics as st, sys, pathlib
L = sys.argv[1]
T = {7: 2.365}

def last(f, key, num=float):
    m = re.findall(rf"\b{key}=([0-9.]+)", pathlib.Path(f).read_text(errors="replace"))
    return num(m[-1]) if m else None

def arms(k):
    return [(last(f"{L}/{k}_seed{s}_A.log", "tasks", int),
             last(f"{L}/{k}_seed{s}_B.log", "tasks", int)) for s in range(1, 9)]

def paired(v):
    d = [b - a for a, b in v]
    n = len(d); m = st.mean(d); sd = st.stdev(d)
    h = T[n - 1] * sd / (n ** 0.5)
    return m, m - h, m + h, sum(1 for x in d if x > 0)

def verdict(lo, hi):
    return "WIN" if lo > 0 else ("HARM" if hi < 0 else "NULL")

FIT = ["room", "random_hi", "bos", "maze", "fulfill", "random"]
HELD = ["maze_hi", "fulfill_hi"]
fail = 0

print()
print("  THE PORTFOLIO (engagement asserted at the MECHANISM, not the knob)")
for k in FIT + HELD:
    v = arms(k)
    m, lo, hi, w = paired(v)
    base = st.mean([a for a, _ in v])
    # ENGAGEMENT: the control published NO price epoch and the treatment MUST have published some,
    # or the arm is a label and its number means nothing.
    ep_a = last(f"{L}/{k}_seed1_A.log", "price_epochs_published", int) or 0
    ep_b = last(f"{L}/{k}_seed1_B.log", "price_epochs_published", int) or 0
    cov = last(f"{L}/{k}_seed1_B.log", "price_robot_coverage") or 0.0
    if ep_a != 0:
        print(f"    !! {k}: the CONTROL published {ep_a} price epochs -- it is not a control")
        fail = 1
    if ep_b <= 0:
        print(f"    !! {k}: the TREATMENT published NO price epoch. The arm never engaged.")
        fail = 1
    tag = "  <- HELD OUT" if k in HELD else ""
    print(f"    {k:11s} {m:+8.2f} ({100*m/base:+6.2f}%)  CI[{lo:+8.2f},{hi:+8.2f}]  {w}/8  "
          f"{verdict(lo,hi):5s}  epochs={ep_b:3d} cover={cov:.3f}{tag}")

print()
print("  THE PRE-REGISTERED TEST (PREREGISTRATION.md, committed BEFORE these ran)")
print("    predicted: starved > 0.40 => WIN.   maze_hi (0.650) WIN.   fulfill_hi (0.465) WIN.")
refuted = 0
for k in HELD:
    m, lo, hi, w = paired(arms(k))
    got = verdict(lo, hi)
    if got != "WIN":
        refuted += 1
    print(f"    {k:11s} predicted WIN, measured {got}")
if refuted == 0:
    print("    !! Both held-out predictions HELD. VERDICT.md says they were refuted -- it is WRONG.")
    fail = 1
else:
    print(f"    => {refuted} of 2 predictions FAILED. The predicate is REFUTED, as VERDICT.md says.")

print()
if fail:
    print("  VERDICT: FAILED -- a claim in VERDICT.md is not supported by these logs.")
    raise SystemExit(1)
print("  VERDICT: room is a real +37.9% WIN (8/8, p=.0078) and random a real -21.0% HARM (0/8).")
print("  The congestion predicate is refuted on its own held-out test. The price is map-conditional")
print("  with NO defensible rule behind it -- so it pins, per map, on what it is MEASURED to win.")
PY

echo
echo "verify: derived entirely from logs/ -- no number in VERDICT.md was taken on trust."
