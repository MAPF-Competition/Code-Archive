#!/usr/bin/env python3
"""Route-length three-way decomposition (ROOT_IMPROVEMENT_PLAN §3 M3).

Input CSV columns: oracle,guide,realized,rot_ticks. The script prints one
summary line that separates field-induced, interaction-induced, and rotation
overhead components. Trace-enabled runs are for mechanism reading only.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import statistics
import sys
from typing import Iterable


@dataclasses.dataclass(frozen=True)
class RouteRow:
    oracle: float
    guide: float
    realized: float
    rot_ticks: float = 0.0


@dataclasses.dataclass(frozen=True)
class RouteParts:
    field_induced: float
    interaction_induced: float
    rot_overhead: float


def safe_ratio(num: float, den: float) -> float:
    if den <= 0:
        return 0.0
    return num / den


def decompose(row: RouteRow) -> RouteParts:
    field = safe_ratio(row.guide, row.oracle) - 1.0 if row.oracle > 0 else 0.0
    interaction = safe_ratio(row.realized, row.guide) - 1.0 if row.guide > 0 else 0.0
    rot = safe_ratio(row.rot_ticks, row.oracle)
    return RouteParts(max(0.0, field), max(0.0, interaction), max(0.0, rot))


def read_rows(lines: Iterable[str]) -> list[RouteRow]:
    reader = csv.DictReader(lines)
    rows: list[RouteRow] = []
    for raw in reader:
        rows.append(
            RouteRow(
                oracle=float(raw.get("oracle", 0) or 0),
                guide=float(raw.get("guide", 0) or 0),
                realized=float(raw.get("realized", 0) or 0),
                rot_ticks=float(raw.get("rot_ticks", 0) or 0),
            )
        )
    return rows


def mean(values: list[float]) -> float:
    return statistics.fmean(values) if values else 0.0


def summarize(rows: list[RouteRow]) -> RouteParts:
    parts = [decompose(row) for row in rows]
    return RouteParts(
        mean([p.field_induced for p in parts]),
        mean([p.interaction_induced for p in parts]),
        mean([p.rot_overhead for p in parts]),
    )


def self_test() -> None:
    parts = decompose(RouteRow(oracle=10, guide=15, realized=21, rot_ticks=3))
    assert abs(parts.field_induced - 0.5) < 1e-9
    assert abs(parts.interaction_induced - 0.4) < 1e-9
    assert abs(parts.rot_overhead - 0.3) < 1e-9


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv", nargs="?", help="CSV with oracle,guide,realized,rot_ticks")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args(argv)

    if args.self_test:
        self_test()
        return 0

    if args.csv:
        with open(args.csv, encoding="utf-8") as fh:
            rows = read_rows(fh)
    else:
        rows = read_rows(sys.stdin)
    summary = summarize(rows)
    print(
        "[ROUTE_DECOMP] "
        f"n={len(rows)} "
        f"field_induced={summary.field_induced:.6f} "
        f"interaction_induced={summary.interaction_induced:.6f} "
        f"rot_overhead={summary.rot_overhead:.6f}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
