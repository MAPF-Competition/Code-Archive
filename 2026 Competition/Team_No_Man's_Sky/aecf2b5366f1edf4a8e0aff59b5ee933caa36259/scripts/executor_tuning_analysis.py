#!/usr/bin/env python3
"""Сравнение CSV executor-tuning прогонов против baseline.

Usage:
    python3 scripts/executor_tuning_analysis.py [--baseline baseline_rolling]
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
from pathlib import Path
from typing import Any


HEADLINE_METRICS = [
    "throughput",
    "motion.stuck_agent_pct_500t",
    "motion.congestion_share_of_wait",
    "motion.dead_tick_fraction",
    "avg step time (ms)",
]

METRICS_LOWER_IS_BETTER = {
    "motion.stuck_agent_pct_500t",
    "motion.congestion_share_of_wait",
    "motion.dead_tick_fraction",
    "avg step time (ms)",
}


def load_csv(path: Path) -> dict[tuple[str, str], dict[str, str]]:
    rows: dict[tuple[str, str], dict[str, str]] = {}
    with open(path, encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows[(r["scenario"], r["planner type"])] = r
    return rows


def to_float(x: Any) -> float | None:
    if x in (None, ""):
        return None
    try:
        v = float(x)
    except ValueError:
        return None
    if math.isnan(v):
        return None
    return v


def delta_pct(new: float | None, base: float | None) -> float | None:
    if new is None or base is None or base == 0:
        return None
    return 100.0 * (new - base) / abs(base)


def signed_better(metric: str, delta: float) -> int:
    lower_better = metric in METRICS_LOWER_IS_BETTER
    if lower_better:
        if delta < -5:
            return 1
        if delta > 5:
            return -1
        return 0
    if delta > 5:
        return 1
    if delta < -5:
        return -1
    return 0


def summarize(
    baseline: dict[tuple[str, str], dict[str, str]],
    variant: dict[tuple[str, str], dict[str, str]],
    label: str,
) -> dict[str, Any]:
    keys = sorted(set(baseline) & set(variant))
    per_metric: dict[str, dict[str, Any]] = {}
    for m in HEADLINE_METRICS:
        deltas: list[float] = []
        wins = losses = 0
        for k in keys:
            br, vr = baseline[k], variant[k]
            if br.get("exit code") != "0" or vr.get("exit code") != "0":
                continue
            bv = to_float(br.get(m))
            vv = to_float(vr.get(m))
            d = delta_pct(vv, bv)
            if d is None:
                continue
            deltas.append(d)
            sb = signed_better(m, d)
            if sb > 0:
                wins += 1
            elif sb < 0:
                losses += 1
        if deltas:
            per_metric[m] = {
                "median": statistics.median(deltas),
                "wins": wins,
                "losses": losses,
                "n": len(deltas),
            }
    return {"label": label, "per_metric": per_metric, "cells": len(keys)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--results-dir", type=Path, default=Path("results"))
    ap.add_argument("--baseline", default="baseline_rolling")
    args = ap.parse_args()

    baseline_path = args.results_dir / f"{args.baseline}.csv"
    if not baseline_path.is_file():
        print(f"baseline not found: {baseline_path}")
        return 1

    baseline = load_csv(baseline_path)
    files = sorted(args.results_dir.glob("tune_*.csv"))
    extras = []
    other_baseline = args.results_dir / "baseline_chain_push.csv"
    if other_baseline.is_file() and args.baseline != "baseline_chain_push":
        extras.append(other_baseline)
    elif (args.results_dir / "baseline_rolling.csv").is_file() and args.baseline != "baseline_rolling":
        extras.append(args.results_dir / "baseline_rolling.csv")

    print(f"Baseline: {baseline_path.name} ({len(baseline)} cells)")
    print(f"{'config':<26}{'thr':>14}{'stuck':>14}{'cong':>14}{'dead':>14}{'subopt':>14}{'step_ms':>14}")
    print("-" * 110)

    for f in extras + files:
        variant = load_csv(f)
        s = summarize(baseline, variant, f.stem)
        row = f"{s['label']:<26}"
        for m in HEADLINE_METRICS:
            pm = s["per_metric"].get(m)
            if not pm:
                row += f"{'—':>14}"
            else:
                tag = f"{pm['median']:+.1f}% {pm['wins']}/{pm['losses']}"
                row += f"{tag:>14}"
        print(row)

    print("\nФормат ячейки: median Δ% | wins(≥5%)/losses(≥5%) из 21 ячейки.")
    print("Для thr бол. = лучше; stuck/cong/dead/subopt/step_ms мен. = лучше.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
