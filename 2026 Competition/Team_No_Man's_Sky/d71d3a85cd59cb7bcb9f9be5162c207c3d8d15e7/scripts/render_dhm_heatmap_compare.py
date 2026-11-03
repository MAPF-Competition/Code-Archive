#!/usr/bin/env python3
"""Сравнить traffic-heatmap'ы двух прогонов (например DHM off vs on) бок-о-бок.

Строит wait/visit-гриды из actualPaths каждого out_*.json (через
analyze_run.build_traffic_heatmaps) и рендерит единый PNG 2×N для глаз:
верхний ряд = wait, нижний = visit; колонки = прогоны. Плюс печатает сводку
(сумма/макс wait, число «горячих» клеток) для количественного сравнения.

Usage:
  python3 scripts/render_dhm_heatmap_compare.py \
      --problem example_problems/game.domain/orz.json \
      --runs LAMBDA0=logs/out/out_..._dhm_lambda=0_....json \
             LAMBDA0.5=logs/out/out_..._dhm_lambda=0.5_....json \
      --out bench_results/orz_infinity/dhm_compare.png
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from analyze_run import build_traffic_heatmaps  # noqa: E402


def parse_runs(items):
    runs = []
    for it in items:
        if "=" not in it:
            raise SystemExit(f"--runs: ожидается LABEL=path, получено {it!r}")
        label, path = it.split("=", 1)
        runs.append((label, Path(path)))
    return runs


def summarize(grid):
    flat = [v for row in grid for v in row if v > 0]
    if not flat:
        return {"sum": 0, "max": 0, "hot_cells": 0, "nonzero_cells": 0}
    flat.sort()
    total = sum(flat)
    threshold = flat[int(len(flat) * 0.99)] if len(flat) > 1 else flat[-1]
    return {
        "sum": total,
        "max": flat[-1],
        "hot_cells": sum(1 for v in flat if v >= threshold),
        "nonzero_cells": len(flat),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--problem", type=Path, required=True)
    ap.add_argument("--runs", nargs="+", required=True,
                    help="LABEL=path/to/out.json (2+ прогона)")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--metrics", nargs="+", default=["wait", "visit"],
                    help="какие гриды рисовать (wait/visit/forward/rotate)")
    ap.add_argument("--cell-px", type=int, default=2)
    args = ap.parse_args()

    runs = parse_runs(args.runs)

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import numpy as np
    except Exception as ex:
        raise SystemExit(f"matplotlib/numpy required: {ex}")

    free = None
    heatmaps_by_run = []
    for label, path in runs:
        if not path.is_file():
            raise SystemExit(f"not a file: {path}")
        hm, free = build_traffic_heatmaps(path, args.problem, free=free)
        if not hm:
            raise SystemExit(f"empty heatmaps for {path} (карту прочитать не удалось?)")
        heatmaps_by_run.append((label, hm))
        print(f"=== {label} ({path.name}) ===")
        for m in args.metrics:
            s = summarize(hm.get(m, []))
            print(f"  {m:7s} sum={s['sum']:>12,} max={s['max']:>8,} "
                  f"hot(p99)={s['hot_cells']:>6,} nonzero={s['nonzero_cells']:>7,}")

    n_metrics = len(args.metrics)
    n_runs = len(heatmaps_by_run)
    rows = len(free)
    cols = len(free[0]) if rows else 0
    wall_mask = np.array([[0 if free[r][c] else 1 for c in range(cols)]
                          for r in range(rows)], dtype=float)

    # фикс ширина субплота ~7", высота по aspect-ratio карты
    sub_w = 7.0
    sub_h = max(1.5, sub_w * rows / max(cols, 1))
    fig, axes = plt.subplots(n_metrics, n_runs,
                             figsize=(sub_w * n_runs, sub_h * n_metrics),
                             squeeze=False)
    for mi, metric in enumerate(args.metrics):
        # общий percentile-cap по всем прогонам этой метрики → честное сравнение цветом
        allvals = []
        for _, hm in heatmaps_by_run:
            allvals.extend(v for row in hm.get(metric, []) for v in row if v > 0)
        cap = sorted(allvals)[int(len(allvals) * 0.99)] if allvals else 1
        cap = max(cap, 1)
        for ri, (label, hm) in enumerate(heatmaps_by_run):
            grid = np.array(hm.get(metric, [[0] * cols] * rows), dtype=float)
            disp = np.clip(grid, 0, cap) / cap
            disp = np.ma.masked_where(wall_mask > 0, disp)
            ax = axes[mi][ri]
            ax.imshow(disp, cmap="inferno", interpolation="nearest")
            ax.imshow(np.ma.masked_where(wall_mask == 0, wall_mask),
                      cmap="gray_r", vmin=0, vmax=1, interpolation="nearest")
            ax.set_title(f"{metric} — {label}", fontsize=9)
            ax.set_xticks([])
            ax.set_yticks([])
    fig.tight_layout()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=130, bbox_inches="tight")
    print(f"\nwrote {args.out}")


if __name__ == "__main__":
    main()
