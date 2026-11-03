#!/usr/bin/env bash
# Re-derive every P3 verdict from the raw per-seed counts. Nothing below is quoted.
set -euo pipefail
cd "$(dirname "$0")"
python3 - <<'PY'
import csv, statistics as st

def load(p):
    rows = list(csv.DictReader(open(p)))
    A = {int(r['seed']): int(r['tasks']) for r in rows if r['label'] == 'A'}
    B = {int(r['seed']): int(r['tasks']) for r in rows if r['label'] == 'B'}
    return [A[s] - B[s] for s in sorted(A) if s in B]

# THE FLOOR, FIRST. An A/A run: identical arms, identical --expect, one binary, one host. Its
# p95|delta| in ABSOLUTE TASKS is the bar every equivalence claim below must clear. A percentage
# borrowed from another map is not a floor, and one draw is not a floor either.
aa = load('aa_calibration.csv')
mags = sorted(abs(d) for d in aa)
i = 0.95 * (len(mags) - 1)
lo, hi = int(i), min(int(i) + 1, len(mags) - 1)
floor = mags[lo] + (i - lo) * (mags[hi] - mags[lo])
print(f"A/A CALIBRATION  n={len(aa)}  |deltas|={mags}")
print(f"  FLOOR = p95|delta| = {floor:.1f} tasks  (warehouse, this binary, this host)\n")

T = {8: 2.365, 6: 2.571}

def verdict(name, path, kind):
    d = load(path)
    n = len(d); m = st.mean(d); sd = st.stdev(d)
    half = T.get(n, 2.365) * sd / n ** 0.5
    a, b = m - half, m + half
    wins = sum(1 for x in d if x < 0)
    print(f"{name}")
    print(f"  n={n}  mean(A-B)={m:+.2f}  sd={sd:.2f}  95% CI [{a:+.2f}, {b:+.2f}]")
    if kind == 'equivalence':
        ok = a >= -floor and b <= floor
        print(f"  EQUIVALENCE (CI entirely within +/-{floor:.1f}): {'PASS' if ok else 'FAIL'}")
        assert ok, "the machinery is NOT free"
    else:
        if a <= 0 <= b:
            print("  EFFECT: NULL -- the CI includes zero")
        elif m > 0:
            print(f"  EFFECT: HARMFUL -- B loses on {n-wins}/{n} seeds, and the CI excludes zero")
        else:
            print(f"  EFFECT: BENEFICIAL -- B wins on {wins}/{n} seeds")
    print()

# THE MACHINERY MUST BE FREE BEFORE THE PRICE MAY BE JUDGED. Two arms, because one could not tell
# the CPU the prewarm burns from the cache the swap throws away.
verdict("ARM B  -- build the epoch, NEVER publish it (the COMPUTATION alone)",
        'arm_B_shadow.csv', 'equivalence')
verdict("ARM B2 -- build AND swap, at Pmax=0 (the MIGRATION alone: same churn, no price)",
        'arm_B2_swap.csv', 'equivalence')
verdict("ARM C  -- the head-on price, Pmax=3", 'arm_C_headon.csv', 'effect')
verdict("ARM C2 -- head-on PLUS the crowd term", 'arm_C2_crowd.csv', 'effect')
print("p3 verify: OK")
PY
