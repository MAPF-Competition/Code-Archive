#!/usr/bin/env python3
"""D2 -- the 2x gate, which the measurement registry did not have.

The campaign's stated goal is TWICE the incumbent. Every bar the registry carried compared
a RATIO to it (>=50%, >=80%, >=95%, "positive portfolio"), and none of them can express
"twice": a plan can pass all of them and still be half of what it set out to be.

    D2(seed) = tasks(candidate, seed) - 2 * tasks(incumbent, seed)

    PASS  =  mean(D2) > 0  AND  95% CI lower bound > 0  AND  sign-test p <= 0.10

It is a DIFFERENCE, not a ratio. A ratio of two noisy counts has no honest confidence
interval, and the noise here is a per-seed task COUNT. Pairing per seed is what makes the
map and the delay draw cancel.

Input is the CSV `scripts/ab_bench.sh` already writes -- seed,label,tasks -- with the
CANDIDATE as one label and the INCUMBENT as the other. Both arms must have run the same
binary with `--expect` on both banners; this script does not re-verify that, it verifies
the arithmetic, and `ab_bench.sh` verifies the arms.

    usage: d2_gate.py <ab.csv> --candidate B --incumbent A
"""
import argparse
import csv
import math
import sys
from collections import defaultdict


def student_t_95(df):
    # Two-sided 95% critical values. Beyond the table the normal approximation is
    # already within a percent, and a D2 run with df > 30 is not the regime we are in.
    table = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365,
             8: 2.306, 9: 2.262, 10: 2.228, 11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145,
             15: 2.131, 16: 2.120, 17: 2.110, 18: 2.101, 19: 2.093, 20: 2.086,
             25: 2.060, 30: 2.042}
    if df in table:
        return table[df]
    keys = sorted(table)
    for k in keys:
        if df < k:
            return table[k]
    return 1.96


def sign_test_p(diffs):
    """Two-sided exact sign test on the number of positive differences."""
    nz = [d for d in diffs if d != 0]
    n = len(nz)
    if n == 0:
        return 1.0
    k = sum(1 for d in nz if d > 0)
    # P(X >= k) + P(X <= n-k) under Binomial(n, 0.5), two-sided.
    def tail(lo, hi):
        return sum(math.comb(n, i) for i in range(lo, hi + 1)) / (2.0 ** n)
    lo = min(k, n - k)
    p = 2.0 * tail(0, lo)
    return min(1.0, p)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--candidate", required=True, help="the label of the atlas arm")
    ap.add_argument("--incumbent", required=True, help="the label of the incumbent arm")
    args = ap.parse_args()

    by_seed = defaultdict(dict)
    with open(args.csv) as fh:
        for row in csv.DictReader(fh):
            by_seed[row["seed"]][row["label"]] = int(row["tasks"])

    seeds = sorted(s for s in by_seed
                   if args.candidate in by_seed[s] and args.incumbent in by_seed[s])
    if len(seeds) < 2:
        print(f"D2: FAIL -- need >= 2 paired seeds, found {len(seeds)}")
        return 1

    print(f"{'seed':>6s} {'candidate':>10s} {'incumbent':>10s} {'2x bar':>8s} {'D2':>8s}")
    diffs = []
    for s in seeds:
        c = by_seed[s][args.candidate]
        i = by_seed[s][args.incumbent]
        d2 = c - 2 * i
        diffs.append(d2)
        print(f"{s:>6s} {c:10d} {i:10d} {2*i:8d} {d2:+8d}")

    n = len(diffs)
    mean = sum(diffs) / n
    var = sum((d - mean) ** 2 for d in diffs) / (n - 1)
    se = math.sqrt(var / n)
    t = student_t_95(n - 1)
    lo, hi = mean - t * se, mean + t * se
    p = sign_test_p(diffs)

    print()
    print(f"n={n}  mean(D2)={mean:+.1f}  sd={math.sqrt(var):.1f}")
    print(f"95% CI: [{lo:+.1f}, {hi:+.1f}]   sign-test p={p:.4f}")

    ok_mean = mean > 0
    ok_ci = lo > 0
    ok_p = p <= 0.10
    print(f"  mean(D2) > 0        : {'PASS' if ok_mean else 'FAIL'}")
    print(f"  95% CI lower > 0    : {'PASS' if ok_ci else 'FAIL'}")
    print(f"  sign-test p <= 0.10 : {'PASS' if ok_p else 'FAIL'}")
    verdict = ok_mean and ok_ci and ok_p
    print()
    print(f"D2 (the 2x gate): {'PASS' if verdict else 'FAIL'}")
    if not verdict and mean < 0:
        # Say how far away it is, so the plan is written against the real number.
        cand = sum(by_seed[s][args.candidate] for s in seeds) / n
        inc = sum(by_seed[s][args.incumbent] for s in seeds) / n
        need = 2 * inc
        print(f"         candidate mean {cand:.0f}, incumbent mean {inc:.0f}, "
              f"the bar is {need:.0f} -- a further {need / max(1e-9, cand):.1f}x")
    return 0 if verdict else 1


if __name__ == "__main__":
    sys.exit(main())
