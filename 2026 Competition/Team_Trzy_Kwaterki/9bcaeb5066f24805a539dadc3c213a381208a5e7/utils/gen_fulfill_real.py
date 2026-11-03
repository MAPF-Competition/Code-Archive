#!/usr/bin/env python3
"""Generate eval-A/C-like warehouse task files by resampling the OFFICIAL
fulfill-dense generator's empirical structure.

Why (7-04): the fulfill-cal* proxies were calibrated to eval completion counts
under OUR combined stack; under the eval-faithful exec-track stack (reference
planner+scheduler) they collapse to ~0.003 tasks/tick (100x below eval) because
their errand legs are near-uniform random pairs (mean 264, p90 ~490, max 627)
while the official generator's legs are tightly bounded (mean 148, max 193 —
consecutive errands never jump more than ~2 100-col bands). Eval fulfill-A/C
differ from the public dense file mainly by ERRANDS PER TASK (A≈6-7, C≈4-5 per
the private-data calibration) — so a faithful proxy = official leg structure ×
the A/C errand mix.

Method: harvest all consecutive-errand legs (from-cell -> to-cell) from the
official file, bucket from-cells on a coarse grid, then random-walk: next
errand = the to-cell of a random observed leg out of the current cell's bucket.
Distinct-consecutive is preserved by construction (observed legs are distinct).

Usage:
  python3 utils/gen_fulfill_real.py tasks/fulfill-dense_10000.tasks \
      out.tasks --n 20000 --errands "6:0.7,7:0.3" --seed 1
"""
import argparse
import collections
import random
import sys

W = 500  # warehouse_long_corridor_large columns
BR, BC = 20, 25  # bucket size (rows x cols) -> 7 x 20 buckets


def bucket(cell):
    return (cell // W // BR, cell % W // BC)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("out")
    ap.add_argument("--n", type=int, default=20000)
    ap.add_argument("--errands", default="6:0.7,7:0.3")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()

    starts = []
    legs_from = collections.defaultdict(list)
    with open(a.src) as f:
        f.readline()  # header comment
        f.readline()  # count
        for line in f:
            cells = [int(x) for x in line.strip().split(',')
                     if x.strip().lstrip('-').isdigit()]
            if not cells:
                continue
            starts.append(cells[0])
            for u, v in zip(cells, cells[1:]):
                legs_from[bucket(u)].append(v)

    vals, wts = [], []
    for part in a.errands.split(','):
        v, w = part.split(':')
        vals.append(int(v))
        wts.append(float(w))

    rng = random.Random(a.seed)
    lens = []
    with open(a.out, 'w') as out:
        out.write("# real-structure proxy resampled from official generator "
                  f"(gen_fulfill_real.py seed={a.seed} errands={a.errands})\n")
        out.write(f"{a.n}\n")
        for _ in range(a.n):
            k = rng.choices(vals, weights=wts)[0]
            cur = rng.choice(starts)
            cells = [cur]
            while len(cells) < k:
                cand = legs_from.get(bucket(cur))
                if not cand:  # empty bucket (shouldn't happen): restart leg
                    cur = rng.choice(starts)
                    continue
                nxt = rng.choice(cand)
                if nxt == cur:
                    continue
                cells.append(nxt)
                cur = nxt
            out.write(",".join(map(str, cells)) + "\n")
            for u, v in zip(cells, cells[1:]):
                lens.append(abs(u // W - v // W) + abs(u % W - v % W))

    lens.sort()
    n = len(lens)
    print(f"wrote {a.out}: {a.n} tasks, mean_errands="
          f"{sum(vals[i]*wts[i] for i in range(len(vals))) / sum(wts):.2f}, "
          f"legs mean={sum(lens)/n:.1f} p50={lens[n//2]} p90={lens[int(n*0.9)]} "
          f"max={lens[-1]}", file=sys.stderr)


if __name__ == "__main__":
    main()
