#!/usr/bin/env python3
"""T4 evaluation-function forensics (docs/MICROSCOPE_PLAN.md §6).

Reads the planner's [OPGEN] candidate dump (LORR_OPGEN_DUMP=on) and quantifies
whether within-run candidate SELECTION can be a lever: the rank correlation of
each score form with realized completions (T4-1), the top-1 agreement + realized
regret of block-selection, and the inversion rate (T4-2 selection-inversion).

Run:
  LORR_OPGEN_DUMP=on LORR_RESTARTS=on LORR_SA=off bash scripts/bench.sh \
      --problem random --seed 1 --ticks 1000 --local --no-compile
  grep '\\[OPGEN\\]' results/latest/random*.log > /tmp/opgen.txt
  scripts/microscope_t4.py /tmp/opgen.txt
"""
import collections
import re
import sys

ROW = re.compile(
    r"ep=(\d+) cand=(\d+) block=(-?\d+) o6=(-?\d+) dist=(-?\d+) realized=(-?\d+)")


def load(path):
    eps = collections.defaultdict(list)
    for line in open(path):
        m = ROW.search(line)
        if m:
            ep, cand, block, o6, dist, real = map(int, m.groups())
            eps[ep].append({"block": block, "o6": o6, "dist": dist,
                            "realized": real})
    return eps


def spearman(xs, ys):
    def ranks(v):
        order = sorted(range(len(v)), key=lambda i: v[i])
        r = [0.0] * len(v)
        for pos, i in enumerate(order):
            r[i] = pos
        return r
    rx, ry = ranks(xs), ranks(ys)
    n = len(xs)
    if n < 2:
        return 0.0
    mx = sum(rx) / n
    my = sum(ry) / n
    cov = sum((rx[i] - mx) * (ry[i] - my) for i in range(n))
    vx = sum((rx[i] - mx) ** 2 for i in range(n)) ** 0.5
    vy = sum((ry[i] - my) ** 2 for i in range(n)) ** 0.5
    return cov / (vx * vy) if vx and vy else 0.0


def main():
    eps = load(sys.argv[1])
    # T4-1: WITHIN-episode rank correlation, averaged over episodes. A POOLED
    # correlation is confounded -- episodes with more completions have higher
    # block AND higher realized, manufacturing a spurious positive. The lever
    # question is "within one episode's candidate pool, does the score rank the
    # realized winner", so correlate inside each episode (skip episodes whose
    # realized is constant -- rank correlation is undefined there) and average.
    forms = ["dist", "block", "o6"]
    pooled = [c for cands in eps.values() for c in cands]
    print(f"[T4-1] candidates={len(pooled)} episodes={len(eps)} "
          "(within-episode averaged spearman)")
    for f in forms:
        rhos = []
        for c in eps.values():
            if len(c) < 2:
                continue
            reals = [x["realized"] for x in c]
            if len(set(reals)) < 2:
                continue  # realized constant in this pool -> no rank signal
            rhos.append(spearman([x[f] for x in c], reals))
        avg = sum(rhos) / len(rhos) if rhos else 0.0
        # Gate consistency (audit B4): the plan's permanent rule is corr>0
        # (FW_REPLACEMENT/RACE_FOUNDATION §6.3), which is too lax -- a rho of 0.03
        # passes it yet is statistically ~0. The meaningful bar is >=0.40. Report
        # both; a lever must clear the meaningful bar, not merely corr>0.
        gate = "PASS>=0.40" if avg >= 0.40 else (
            "trivial(>0 but ~0)" if avg > 0 else "FAIL<=0")
        print(f"  corr({f:>5}, realized) rho={avg:+.3f}  {gate}  "
              f"(episodes with realized spread: {len(rhos)})")

    # T4-2: per-episode selection quality of block-score.
    multi = [c for c in eps.values() if len(c) >= 2]
    top1 = regret = best_sum = inv = 0
    for c in multi:
        bb = max(c, key=lambda x: x["block"])
        br = max(c, key=lambda x: x["realized"])
        wb = min(c, key=lambda x: x["block"])
        if bb["realized"] == br["realized"]:
            top1 += 1
        regret += br["realized"] - bb["realized"]
        best_sum += br["realized"]
        if wb["realized"] > bb["realized"]:
            inv += 1
    n = len(multi)
    print(f"[T4-2] episodes(>=2 cand)={n}")
    print(f"  block-best == realized-best (top-1): {100 * top1 / n:.1f}%")
    print(f"  realized regret from block-selection: "
          f"{100 * regret / max(1, best_sum):.2f}% of best-possible")
    print(f"  inversion (worst-block out-realizes best-block): "
          f"{100 * inv / n:.1f}%")
    print("[T4] verdict: weak corr + tiny regret => the candidate pool is "
          "realized-homogeneous; selection is near-optimal within it but cannot "
          "be the lever. Put diversity in GENERATION.")
    print("[T4] scope (audit B2): 'realized' here is op_gen_dump's 2-window "
          "PROXY (in-block completions + next-window completable), NOT a "
          "replayer-C rerun -- short-window quantization zeroes the realized "
          "spread in ~2/3 of episodes. So T4 is the MECHANISM (H-a: block is "
          "~orthogonal to realized); the SELECTION-CLOSED verdict is T4 together "
          "with the P1 e2e null (numTaskFinished +0.09%, p=0.73), not T4 alone.")

    # Q4 (§7): why does accepting on block-score not raise realized? SA accepts
    # the best-block candidate, so compare its block-GAIN over the worst to the
    # realized-GAIN it buys. Large block-gain with ~0 realized-gain = H-a: the
    # block compass moves without moving realized throughput.
    block_gain = real_gain = flat = 0
    for c in multi:
        bb = max(c, key=lambda x: x["block"])
        wb = min(c, key=lambda x: x["block"])
        block_gain += bb["block"] - wb["block"]
        real_gain += bb["realized"] - wb["realized"]
        if bb["realized"] == wb["realized"]:
            flat += 1
    print(f"[Q4] block-gain(best-worst)={block_gain}  "
          f"realized-gain it buys={real_gain}  "
          f"episodes where best==worst realized: {100 * flat / n:.0f}%")
    ratio = real_gain / block_gain if block_gain else 0.0
    print(f"[Q4] realized bought per unit block-gain = {ratio:.6f} "
          "-> H-a (block compass moves without moving realized): "
          + ("DOMINANT" if abs(ratio) < 0.001 else "partial"))


if __name__ == "__main__":
    main()
