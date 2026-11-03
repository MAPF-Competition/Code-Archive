#!/usr/bin/env python3
"""Compare two benchmark tags (A/B) from run_matrix.py summaries.

Usage: score.py --outdir out --base <tagA> --cand <tagB>
Prints a per-instance markdown table with mean±sd tasks and the delta,
flags regressions in error counts, and a paired verdict.
"""
import argparse
import csv
import math
import os
from collections import defaultdict


def load(outdir, tag):
    rows = defaultdict(list)
    with open(os.path.join(outdir, tag, "summary.csv")) as f:
        for r in csv.DictReader(f):
            rows[r["instance"]].append(r)
    return rows


def stats(vals):
    n = len(vals)
    mu = sum(vals) / n
    sd = math.sqrt(sum((v - mu) ** 2 for v in vals) / (n - 1)) if n > 1 else 0.0
    return mu, sd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--outdir", default="out")
    ap.add_argument("--base", required=True)
    ap.add_argument("--cand", required=True)
    args = ap.parse_args()

    A, B = load(args.outdir, args.base), load(args.outdir, args.cand)
    insts = sorted(set(A) | set(B))
    print(f"| instance | {args.base} tasks | {args.cand} tasks | Δ% | excess_wait Δ | errors(cand) |")
    print("|---|---|---|---|---|---|")
    wins = losses = 0
    for i in insts:
        a = [int(r["tasks"]) for r in A.get(i, []) if int(r["tasks"]) >= 0]
        b = [int(r["tasks"]) for r in B.get(i, []) if int(r["tasks"]) >= 0]
        if not a or not b:
            print(f"| {i} | {'-' if not a else ''} | {'-' if not b else ''} | MISSING | | |")
            continue
        (ma, sa), (mb, sb) = stats(a), stats(b)
        d = 100.0 * (mb - ma) / ma if ma else float("inf")
        sig = "**" if abs(mb - ma) > (sa + sb) and abs(d) > 0.5 else ""
        if mb > ma:
            wins += 1
        elif mb < ma:
            losses += 1
        ewa = [int(r["excess_wait"]) for r in A.get(i, []) if r.get("excess_wait") not in (None, "", "-")]
        ewb = [int(r["excess_wait"]) for r in B.get(i, []) if r.get("excess_wait") not in (None, "", "-")]
        ew = f"{stats(ewb)[0]-stats(ewa)[0]:+.0f}" if ewa and ewb else "-"
        errs = sum(int(r.get("planner_errors", 0)) + int(r.get("schedule_errors", 0)) for r in B.get(i, []))
        etag = f"⚠️{errs}" if errs else "0"
        print(f"| {i} | {ma:.0f}±{sa:.0f} | {mb:.0f}±{sb:.0f} | {sig}{d:+.1f}%{sig} | {ew} | {etag} |")
    print(f"\nverdict: {wins} up / {losses} down (bold = beyond ±1sd noise)")


if __name__ == "__main__":
    main()
