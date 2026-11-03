#!/usr/bin/env python3
"""Paired A/B statistics for seed-multiplexed benchmark runs.

Input: CSV with rows  seed,label,tasks  (header optional). Exactly two
labels; rows are paired by seed. Reports the per-seed deltas, the mean
difference with a 95% t-confidence interval, and a two-sided sign test.

Pure stdlib by design (the bench host has no scipy). Run with --self-test
to verify the math (used by tests/benchmark_tooling_guard_test.sh).
"""
import math
import sys

# Two-sided 95% Student-t critical values, df 1..30; 1.96 beyond.
T_TABLE = [
    12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262, 2.228,
    2.201, 2.179, 2.160, 2.145, 2.131, 2.120, 2.110, 2.101, 2.093, 2.086,
    2.080, 2.074, 2.069, 2.064, 2.060, 2.056, 2.052, 2.048, 2.045, 2.042,
]


def t_crit(df):
    if df < 1:
        raise ValueError("need at least 2 paired samples")
    return T_TABLE[df - 1] if df <= len(T_TABLE) else 1.96


def sign_test_p(deltas):
    """Two-sided exact sign test; zero deltas are dropped."""
    pos = sum(1 for d in deltas if d > 0)
    neg = sum(1 for d in deltas if d < 0)
    n = pos + neg
    if n == 0:
        return 1.0
    k = min(pos, neg)
    tail = sum(math.comb(n, i) for i in range(0, k + 1)) * (0.5 ** n)
    return min(1.0, 2.0 * tail)


def paired_stats(deltas):
    n = len(deltas)
    mean = sum(deltas) / n
    if n < 2:
        return {"n": n, "mean": mean, "sd": float("nan"),
                "ci": (float("nan"), float("nan")), "sign_p": sign_test_p(deltas)}
    var = sum((d - mean) ** 2 for d in deltas) / (n - 1)
    sd = math.sqrt(var)
    half = t_crit(n - 1) * sd / math.sqrt(n)
    return {"n": n, "mean": mean, "sd": sd,
            "ci": (mean - half, mean + half), "sign_p": sign_test_p(deltas)}


def read_csv(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("seed,"):
                continue
            seed, label, tasks = line.split(",", 2)
            rows.append((seed, label, int(tasks)))
    return rows


def report(rows):
    labels = []
    for _, label, _ in rows:
        if label not in labels:
            labels.append(label)
    if len(labels) != 2:
        raise SystemExit(f"expected exactly 2 labels, got {labels}")
    a, b = labels
    by_seed = {}
    for seed, label, tasks in rows:
        by_seed.setdefault(seed, {})[label] = tasks
    pairs = [(s, v[a], v[b]) for s, v in sorted(by_seed.items())
             if a in v and b in v]
    if not pairs:
        raise SystemExit("no complete seed pairs")
    deltas = [va - vb for _, va, vb in pairs]
    st = paired_stats(deltas)

    print(f"A = {a}")
    print(f"B = {b}")
    print(f"{'seed':>6} {'A':>8} {'B':>8} {'A-B':>7}")
    for s, va, vb in pairs:
        print(f"{s:>6} {va:>8} {vb:>8} {va - vb:>+7}")
    mean_b = sum(vb for _, _, vb in pairs) / len(pairs)
    rel = 100.0 * st["mean"] / mean_b if mean_b else float("nan")
    lo, hi = st["ci"]
    print(f"\nn={st['n']}  mean(A-B)={st['mean']:+.2f}  ({rel:+.2f}% vs B)"
          f"  sd={st['sd']:.2f}")
    print(f"95% CI: [{lo:+.2f}, {hi:+.2f}]   sign-test p={st['sign_p']:.4f}")
    if lo > 0:
        print("VERDICT: A > B (significant at 95%)")
    elif hi < 0:
        print("VERDICT: A < B (significant at 95%)")
    else:
        print("VERDICT: no significant difference (CI includes 0)")


def self_test():
    # Known-answer checks for the math above.
    st = paired_stats([2, 3, 1, 4, 2])
    assert st["n"] == 5
    assert abs(st["mean"] - 2.4) < 1e-9
    assert abs(st["sd"] - math.sqrt(1.3)) < 1e-9
    half = 2.776 * math.sqrt(1.3) / math.sqrt(5)
    assert abs(st["ci"][0] - (2.4 - half)) < 1e-9
    assert abs(st["ci"][1] - (2.4 + half)) < 1e-9
    assert st["ci"][0] > 0  # significant
    assert abs(st["sign_p"] - 2 * 0.5 ** 5) < 1e-12

    st = paired_stats([1, -1, 2, -2])
    assert abs(st["mean"]) < 1e-9
    assert st["ci"][0] < 0 < st["ci"][1]  # not significant
    assert abs(st["sign_p"] - 1.0) < 1e-9

    # Zero deltas drop out of the sign test.
    assert abs(sign_test_p([0, 0, 1]) - 1.0) < 1e-9
    assert t_crit(40) == 1.96
    print("ab_stats self-test: ok")


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--self-test":
        self_test()
    elif len(sys.argv) == 2:
        report(read_csv(sys.argv[1]))
    else:
        raise SystemExit(__doc__)
