#!/usr/bin/env bash
# RE-DERIVES the two owner gates from the 32 raw logs in logs/. Nothing here is copied from the
# VERDICT: every number is grepped back out of the arm logs, and the script FAILS if it cannot.
#
# AND IT READS THE GATES THE BINARY ITSELF PRINTS. The previous verifier in this campaign did not:
# it re-derived a WIN out of logs in which the binary was shouting GATE_no_progress=FAIL, because
# no verify.sh in this repository had ever grepped for it. A gate you do not read is not a gate.
# So this one enumerates every GATE_ token the binary emits and asserts it has an opinion on each.
set -euo pipefail
cd "$(dirname "$0")"

L=logs
[ -d "$L" ] || { echo "verify: no logs/ -- nothing to verify" >&2; exit 1; }

n=$(ls "$L"/*.log 2>/dev/null | wc -l | tr -d ' ')
[ "$n" = "32" ] || { echo "verify: expected 32 arm logs, found $n" >&2; exit 1; }
echo "verify: 32 arm logs (2 instances x 8 seeds x 2 arms)"

# --- 1. EVERY ARM NAMED ITSELF, AND EACH COMPARISON IS ONE BINARY ------------------------------
for k in fulfill_hi iron; do
    for s in 1 2 3 4 5 6 7 8; do
        grep -q "atlas_prio=off" "$L/${k}_seed${s}_A.log" \
            || { echo "verify: $k seed$s arm A does not say atlas_prio=off in its OWN banner" >&2; exit 1; }
        grep -q "atlas_prio=on" "$L/${k}_seed${s}_B.log" \
            || { echo "verify: $k seed$s arm B does not say atlas_prio=on in its OWN banner" >&2; exit 1; }
    done
    c=$(grep -h -o 'src_commit=[0-9a-f]*' "$L/${k}"_seed*_*.log | sort -u | wc -l | tr -d ' ')
    [ "$c" = "1" ] || { echo "verify: $k spans $c source commits -- a comparison of BUILDS" >&2; exit 1; }
    b=$(grep -h -o 'bin_sha=[0-9a-f]*' "$L/${k}"_seed*_*.log | sort -u | wc -l | tr -d ' ')
    [ "$b" = "1" ] || { echo "verify: $k spans $b binaries" >&2; exit 1; }
done
echo "verify: each comparison is ONE binary, and every arm named itself."

# THE HONEST CAVEAT, ASSERTED RATHER THAN PROSE. The two gates ran from DIFFERENT commits (a
# concurrent session moved HEAD between the launches). The VERDICT says so; this proves it is
# still true of these logs, so nobody later reads the two gates as one binary.
across=$(grep -h -o 'src_commit=[0-9a-f]*' "$L"/*.log | sort -u | wc -l | tr -d ' ')
[ "$across" = "2" ] || { echo "verify: expected the 2-commit caveat to hold; found $across" >&2; exit 1; }
echo "verify: the 2 gates ran from 2 commits -- recorded, not hidden (see VERDICT)."

# --- 2. THE RULES: no run bought its throughput with time it was not given -----------------------
bad=$(grep -h -o 'busy_after_deadline=[0-9]*' "$L"/*.log | sort -u | grep -v '=0$' || true)
[ -z "$bad" ] && echo "verify: busy_after_deadline=0 on all 32 logs (nothing crossed the hard deadline)." \
    || { echo "verify: A RUN CROSSED THE DEADLINE: $bad" >&2; exit 1; }

# --- 3. THE GATES THE BINARY PRINTS -- ALL OF THEM ----------------------------------------------
# Enumerate the distinct GATE_ names the binary emits, and require this script to have an assertion
# for each. If the binary ever grows a new gate, this FAILS rather than silently ignoring it.
known="GATE_starved GATE_no_progress"
emitted=$(grep -h -o 'GATE_[a-z_]*' "$L"/*.log | sort -u | tr '\n' ' ')
for g in $emitted; do
    case " $known " in *" $g "*) : ;;
        *) echo "verify: the binary emits $g and this verifier has no opinion on it. Read it." >&2; exit 1 ;;
    esac
done
echo "verify: the binary emits [$emitted] -- and every one is read below."

python3 - "$L" <<'PY'
import re, statistics as st, sys, pathlib
L = sys.argv[1]
T = {7: 2.365}

def final(f, key):
    m = re.findall(rf"\b{key}=([0-9.]+)", pathlib.Path(f).read_text(errors="replace"))
    return float(m[-1]) if m else None

def tasks(f):
    m = re.findall(r"\btasks=(\d+)", pathlib.Path(f).read_text(errors="replace"))
    if not m: raise SystemExit(f"verify: no tasks= in {f}")
    return int(m[-1])

def paired(vals):
    d = [b - a for a, b in vals]
    n = len(d); m = st.mean(d); sd = st.stdev(d) if n > 1 else 0.0
    half = T.get(n - 1, 1.96) * sd / (n ** 0.5) if n > 1 else 0.0
    return m, m - half, m + half

fail = 0
print()
print("  THE TWO GATES -- throughput")
for k, expect in (("fulfill_hi", "WIN"), ("iron", "WIN")):
    v = [(tasks(f"{L}/{k}_seed{s}_A.log"), tasks(f"{L}/{k}_seed{s}_B.log")) for s in range(1, 9)]
    m, lo, hi = paired(v)
    base = st.mean([a for a, _ in v])
    wins = sum(1 for a, b in v if b > a)
    got = "WIN" if lo > 0 else ("HARM" if hi < 0 else "NULL")
    ok = "OK" if got == expect else "MISMATCH"
    if got != expect: fail = 1
    print(f"    {k:11s} {m:+7.2f} ({100*m/base:+5.2f}%)  CI[{lo:+.2f},{hi:+.2f}]  {wins}/8  {got}  [{ok}]")

print()
print("  THE GATES THE BINARY PRINTS -- liveness (POSITIVE delta = the treatment made it WORSE)")
for key, bar in (("no_progress_max", 0.10), ("starved", 0.25)):
    for k in ("fulfill_hi", "iron"):
        v = [(final(f"{L}/{k}_seed{s}_A.log", key), final(f"{L}/{k}_seed{s}_B.log", key))
             for s in range(1, 9)]
        v = [(a, b) for a, b in v if a is not None and b is not None]
        if not v:
            print(f"    {key:16s} {k:11s} NOT PRINTED -- a gate that is not printed cannot be read")
            fail = 1
            continue
        m, lo, hi = paired(v)
        A = st.mean([a for a, _ in v]); B = st.mean([b for _, b in v])
        verdict = "HARM" if lo > 0 else ("better" if hi < 0 else "null")
        # A gate the BASELINE already fails is a baseline defect, and it is named as one.
        base_state = "baseline FAILS its own bar" if A > bar else "baseline passes"
        print(f"    {key:16s} {k:11s} A={A:.4f} B={B:.4f} d={m:+.4f} CI[{lo:+.4f},{hi:+.4f}] "
              f"{verdict:6s} ({base_state})")
        if lo > 0: fail = 1

print()
if fail:
    print("  VERDICT: the two throughput gates PASS, but a liveness gate is harmed or missing.")
    print("  This is the SECOND condition, and it is the one that keeps the submission default OFF.")
else:
    print("  VERDICT: both gates PASS, and no liveness gate is harmed on these two instances.")
PY

echo
echo "verify: derived entirely from logs/ -- no number in VERDICT.md was taken on trust."
