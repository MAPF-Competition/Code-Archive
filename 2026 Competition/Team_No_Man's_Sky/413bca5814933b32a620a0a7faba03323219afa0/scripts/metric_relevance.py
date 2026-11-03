#!/usr/bin/env python3
"""Оценка релевантности motion-метрик по результатам бенчмарка.

Читает logs/benchmark_results.csv (или переданный путь) и для каждой
motion-метрики считает:
  - non-null count
  - min / max / mean / stdev
  - coefficient of variation (CV = stdev / |mean|)
  - Spearman rank correlation с throughput

Классификация:
  - IRRELEVANT: CV < 0.05 или все NaN/одинаковые
  - REDUNDANT:  |corr_thr| ≥ 0.85 — дублирует throughput
  - RELEVANT:   CV ≥ 0.05 и |corr_thr| < 0.85 — даёт новую информацию

Печатает сортированную таблицу + сводку.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path


def _to_float(s: str):
    if s is None or s == "" or s == "nan":
        return None
    try:
        v = float(s)
        if v != v:  # NaN
            return None
        return v
    except ValueError:
        return None


def spearman(xs: list[float], ys: list[float]) -> float:
    """Ранговая корреляция Спирмена по двум спискам равной длины."""
    if len(xs) < 3 or len(xs) != len(ys):
        return float("nan")

    def ranks(vs: list[float]) -> list[float]:
        indexed = sorted(enumerate(vs), key=lambda t: t[1])
        r = [0.0] * len(vs)
        i = 0
        while i < len(indexed):
            j = i
            while j + 1 < len(indexed) and indexed[j + 1][1] == indexed[i][1]:
                j += 1
            avg_rank = (i + j) / 2.0 + 1.0
            for k in range(i, j + 1):
                r[indexed[k][0]] = avg_rank
            i = j + 1
        return r

    rx = ranks(xs)
    ry = ranks(ys)
    n = len(rx)
    mx = sum(rx) / n
    my = sum(ry) / n
    num = sum((a - mx) * (b - my) for a, b in zip(rx, ry))
    dx = math.sqrt(sum((a - mx) ** 2 for a in rx))
    dy = math.sqrt(sum((b - my) ** 2 for b in ry))
    if dx == 0 or dy == 0:
        return float("nan")
    return num / (dx * dy)


def main() -> int:
    ap = argparse.ArgumentParser(description="Оценить релевантность motion-метрик по CSV бенчмарка.")
    ap.add_argument("csv_path", type=Path, nargs="?",
                    default=Path("logs/benchmark_results.csv"),
                    help="Путь к CSV с результатами (default: logs/benchmark_results.csv).")
    ap.add_argument("--target", default="throughput",
                    help="Целевая метрика для Spearman (default: throughput).")
    ap.add_argument("--min-cv", type=float, default=0.05,
                    help="Порог CV для релевантности (default: 0.05).")
    ap.add_argument("--redundant-corr", type=float, default=0.85,
                    help="|corr| ≥ этого — redundant с target (default: 0.85).")
    args = ap.parse_args()

    if not args.csv_path.is_file():
        print(f"No CSV at {args.csv_path}", file=sys.stderr)
        return 1

    with open(args.csv_path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    if not rows:
        print("Empty CSV", file=sys.stderr)
        return 1
    fields = reader.fieldnames or []

    ok = [r for r in rows if r.get("exit code") == "0" and r.get("throughput", "") != ""]
    if not ok:
        print("No successful rows in CSV", file=sys.stderr)
        return 1
    print(f"Rows: {len(rows)} total, {len(ok)} successful\n")

    target = args.target
    t_vals = [_to_float(r.get(target, "")) for r in ok]
    valid_idx_for_target = [i for i, v in enumerate(t_vals) if v is not None]
    if len(valid_idx_for_target) < 3:
        print(f"Not enough non-null target ({target}) values", file=sys.stderr)
        return 1

    # Определяем мотион-метрики: всё, что после колонки 'note' в fieldnames.
    try:
        note_idx = fields.index("note")
        motion_fields = fields[note_idx + 1:]
    except ValueError:
        motion_fields = []
    if not motion_fields:
        motion_fields = [
            f for f in fields
            if f not in (
                "task type", "scenario", "map type", "test id",
                "scheduler type", "planner type", "graph guidance type",
                "agents num", "steps num", "finished tasks", "throughput",
                "F", "R", "C", "w", "T", "total actions",
                "F dur", "R dur", "C dur", "w dur", "T dur", "total dur",
                "avg step time (ms)", "avg scheduler time (ms)", "avg planner time (ms)",
                "schedule errors", "planner errors", "exit code", "wall time (s)",
                "note",
            )
        ]

    results: list[dict] = []
    for m in motion_fields:
        vals = [_to_float(r.get(m, "")) for r in ok]
        pairs = [(vals[i], t_vals[i]) for i in range(len(ok))
                 if vals[i] is not None and t_vals[i] is not None]
        n = len(pairs)
        if n < 3:
            results.append({
                "metric": m, "n": n, "mean": float("nan"), "stdev": float("nan"),
                "cv": float("nan"), "min": float("nan"), "max": float("nan"),
                "corr_thr": float("nan"), "verdict": "NO_DATA",
            })
            continue
        xs = [p[0] for p in pairs]
        ys = [p[1] for p in pairs]
        mean_x = sum(xs) / n
        var_x = sum((x - mean_x) ** 2 for x in xs) / n
        std_x = math.sqrt(var_x)
        cv = (std_x / abs(mean_x)) if mean_x != 0 else float("inf")
        corr = spearman(xs, ys)
        mn = min(xs)
        mx = max(xs)
        if cv < args.min_cv or (mx - mn) == 0:
            verdict = "IRRELEVANT"
        elif abs(corr) >= args.redundant_corr:
            verdict = "REDUNDANT"
        else:
            verdict = "RELEVANT"
        results.append({
            "metric": m, "n": n, "mean": mean_x, "stdev": std_x,
            "cv": cv, "min": mn, "max": mx,
            "corr_thr": corr, "verdict": verdict,
        })

    def _sort_key(r):
        order = {"RELEVANT": 0, "REDUNDANT": 1, "IRRELEVANT": 2, "NO_DATA": 3}
        corr = r["corr_thr"]
        corr_mag = abs(corr) if corr == corr else -1
        return (order.get(r["verdict"], 9), -corr_mag)

    results.sort(key=_sort_key)

    header = f"{'metric':<32} {'n':>3} {'mean':>12} {'stdev':>12} {'CV':>8} {'min':>12} {'max':>12} {'corr_thr':>9} {'verdict':>10}"
    print(header)
    print("-" * len(header))

    def fmt(v):
        if v is None:
            return ""
        if isinstance(v, float):
            if v != v:
                return "nan"
            if abs(v) >= 1000:
                return f"{v:.2f}"
            if abs(v) >= 1:
                return f"{v:.4f}"
            if abs(v) >= 0.001:
                return f"{v:.4f}"
            return f"{v:.2e}"
        return str(v)

    groups = {"RELEVANT": [], "REDUNDANT": [], "IRRELEVANT": [], "NO_DATA": []}
    for r in results:
        groups.setdefault(r["verdict"], []).append(r)
        print(f"{r['metric']:<32} {r['n']:>3} {fmt(r['mean']):>12} {fmt(r['stdev']):>12} "
              f"{fmt(r['cv']):>8} {fmt(r['min']):>12} {fmt(r['max']):>12} "
              f"{fmt(r['corr_thr']):>9} {r['verdict']:>10}")

    print()
    print(f"Summary vs target='{target}':")
    for k in ("RELEVANT", "REDUNDANT", "IRRELEVANT", "NO_DATA"):
        print(f"  {k:<10} {len(groups.get(k, []))}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
