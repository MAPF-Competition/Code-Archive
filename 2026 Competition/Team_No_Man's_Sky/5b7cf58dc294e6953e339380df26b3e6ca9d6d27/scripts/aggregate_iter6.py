#!/usr/bin/env python3
"""Агрегатор результатов iter6 multi-seed bench.

Читает CSV (где каждая (scenario, planner) повторена N раз через
дублирование --planners в benchmark.py) и считает mean/std/min/max
throughput по группам.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from collections import defaultdict
from pathlib import Path


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--csv",
        type=Path,
        default=Path("results/iter6_multiseed.csv"),
        help="Входной CSV (дефолт: results/iter6_multiseed.csv).",
    )
    ap.add_argument(
        "--metric",
        default="finished tasks",
        help="Колонка для агрегации (дефолт: finished tasks).",
    )
    return ap.parse_args()


def stddev(values: list[float]) -> float:
    if len(values) < 2:
        return 0.0
    mean = sum(values) / len(values)
    var = sum((value - mean) ** 2 for value in values) / (len(values) - 1)
    return math.sqrt(var)


def main() -> int:
    args = parse_args()
    csv_path = args.csv
    if not csv_path.is_file():
        print(f"CSV не найден: {csv_path}", file=sys.stderr)
        return 1

    groups: dict[tuple[str, str], list[float]] = defaultdict(list)
    with open(csv_path, encoding="utf-8") as csv_file:
        reader = csv.DictReader(csv_file)
        for row in reader:
            scenario = row["scenario"]
            planner = row["planner type"]
            try:
                value = float(row[args.metric])
            except (KeyError, ValueError):
                continue
            groups[(scenario, planner)].append(value)

    if not groups:
        print("Нет данных", file=sys.stderr)
        return 1

    scenarios = sorted({key[0] for key in groups})
    planners = sorted({key[1] for key in groups})

    print(f"\n=== Aggregated {args.metric} (mean ± std, [min..max], n=runs) ===\n")
    header = f"{'scenario':<10}"
    for planner in planners:
        header += f" | {planner:<22}"
    print(header)
    print("-" * len(header))

    for scenario in scenarios:
        row = f"{scenario:<10}"
        for planner in planners:
            values = groups.get((scenario, planner), [])
            if not values:
                row += f" | {'-':<22}"
                continue
            mean = sum(values) / len(values)
            sd = stddev(values)
            row += f" | {mean:>6.0f}±{sd:>4.0f} [{int(min(values))}..{int(max(values))}]"
        print(row)

    print(f"\n=== Per-cell raw runs (n={args.metric}) ===\n")
    for scenario in scenarios:
        for planner in planners:
            values = groups.get((scenario, planner), [])
            if not values:
                continue
            print(
                f"{scenario:<10} {planner:<25} n={len(values)} "
                f"vals={[round(value, 1) for value in values]}"
            )

    print("\n=== Sum of means by planner (across all scenarios) ===\n")
    planner_totals: dict[str, float] = {}
    for planner in planners:
        total = 0.0
        for scenario in scenarios:
            values = groups.get((scenario, planner), [])
            if values:
                total += sum(values) / len(values)
        planner_totals[planner] = total
    for planner, total in sorted(
        planner_totals.items(), key=lambda kv: kv[1], reverse=True
    ):
        print(f"  {planner:<25} sum_of_means = {total:>10.1f}")

    print("\n=== Coefficient of variation (CV = std/mean, %) per cell ===\n")
    for scenario in scenarios:
        for planner in planners:
            values = groups.get((scenario, planner), [])
            if len(values) < 2:
                continue
            mean = sum(values) / len(values)
            sd = stddev(values)
            cv_percent = (sd / mean * 100) if mean else 0
            marker = " *** HIGH" if cv_percent > 10 else ""
            print(
                f"  {scenario:<10} {planner:<25} CV={cv_percent:>5.1f}%{marker}"
            )

    return 0


if __name__ == "__main__":
    sys.exit(main())
