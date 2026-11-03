#!/usr/bin/env python3
"""Official-style LoRR scoring across local benchmark tags.

The competition scores each instance as
    score(entry, instance) = tasks(entry) / tasks(virtual_best)
where virtual_best is the best result any entry achieved on that instance,
and an entry's total is the sum over instances. Locally, the "entries" are
the tags you pass; the virtual best is taken across those tags. Instances
where every tag finished 0 tasks are skipped (no one gets credit — same
effect as the official rule).

Usage:
  python3 bench/score.py --suite bench50 ex-baseline ex-final-v1 [more tags]
"""
import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path

RESULTS = Path(__file__).resolve().parent / "results"


def load(tag: str, suite: str) -> dict:
    p = RESULTS / tag / suite / "summary.csv"
    if not p.exists():
        sys.exit(f"missing results: {p}")
    out = {}
    for r in csv.DictReader(open(p)):
        try:
            out[r["instance"]] = max(0, int(r["tasks_finished"]))
        except ValueError:
            out[r["instance"]] = 0
    return out


def domain(name: str) -> str:
    return name.split("-")[0].upper() if "-" in name else name.upper()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("tags", nargs="+", help="result tags to score against each other")
    ap.add_argument("--suite", default="bench25")
    ap.add_argument("--per-instance", action="store_true", help="print every instance row")
    args = ap.parse_args()

    data = {t: load(t, args.suite) for t in args.tags}
    insts = sorted(set.intersection(*(set(d) for d in data.values())))
    if not insts:
        sys.exit("no common instances across tags")

    scores = defaultdict(float)
    dom_scores = defaultdict(lambda: defaultdict(float))
    dom_counts = defaultdict(int)
    skipped = 0
    for n in insts:
        vbest = max(data[t][n] for t in args.tags)
        if vbest == 0:
            skipped += 1
            continue
        dom_counts[domain(n)] += 1
        if args.per_instance:
            row = "  ".join(f"{t}={data[t][n]}({data[t][n]/vbest:.2f})" for t in args.tags)
            print(f"{n:22s} vbest={vbest:5d}  {row}")
        for t in args.tags:
            r = data[t][n] / vbest
            scores[t] += r
            dom_scores[domain(n)][t] += r

    scored = len(insts) - skipped
    print(f"\n{len(insts)} instances, {scored} scored, {skipped} skipped (all-zero)")
    print(f"\n{'domain':12s}(n)  " + "  ".join(f"{t:>18s}" for t in args.tags))
    for d in sorted(dom_scores):
        print(f"{d:12s}({dom_counts[d]:2d})  "
              + "  ".join(f"{dom_scores[d][t]:18.2f}" for t in args.tags))
    print(f"\n{'TOTAL SCORE':16s}  " + "  ".join(f"{scores[t]:18.2f}" for t in args.tags)
          + f"   (max possible {scored})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
