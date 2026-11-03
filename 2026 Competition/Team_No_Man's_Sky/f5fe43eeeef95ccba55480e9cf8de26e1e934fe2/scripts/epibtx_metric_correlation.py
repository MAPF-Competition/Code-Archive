#!/usr/bin/env python3
"""Корреляция стенд-метрик EPIBTX с реальным lifelong-throughput.

Стенд (`scripts/epibtx_snapshot_bench.py --metrics`) печатает доп-колонки метрик в
per-snapshot CSV. Этот инструмент сопоставляет их с numTaskFinished из реального
сима (run_remote.sh) и считает Spearman + Pearson для КАЖДОЙ метрики — чтобы
выбрать ту, что монотонно коррелирует с throughput лучше старого one-step score.

Два режима:

  aggregate — усреднить per-snapshot replay CSV по тикам в ОДНУ строку
              (config,scenario,<каждая метрика>) и дописать её в stand_metrics.csv.
              Запускать по одному разу на каждый (config,scenario) стенд-прогон.

  correlate — прочитать stand_metrics.csv (config,scenario,<метрики>) и
              throughput.csv (config,scenario,throughput), сджойнить по
              (config,scenario) и напечатать:
                * Spearman+Pearson каждой метрики vs throughput — POOLED и
                  PER-SCENARIO (среднее по сценариям) — последнее решающее;
                * anti-gaming проверку: ранжирует ли метрика «плохой» конфиг
                  (gate) НИЖЕ base согласно своему знаку корреляции.

Stdlib-only (csv, math, statistics) — как остальные analysis-скрипты репо.
"""
from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from pathlib import Path

# Метрики, печатаемые epibtx_replay (LORR_EPIBTX_REPLAY_METRICS=1). Порядок и имена
# обязаны совпадать с tools/epibtx_replay.cpp и METRIC_COLS в epibtx_snapshot_bench.py.
METRIC_COLS = [
    "old_score", "motion_ratio_free", "free_cnt", "forward_commit_ratio",
    "path_progress_forward", "path_progress_forward_mean", "goal_arrival_count",
    "goal_arrival_credit", "unproductive_wait_share", "proximity_weighted_progress",
    "spin_share",
]
# free_cnt — вспомогательный счётчик (вес), не метрика-предиктор.
PREDICTOR_COLS = [c for c in METRIC_COLS if c != "free_cnt"]


def _to_float(s):
    if s is None or s == "" or s == "nan":
        return None
    try:
        v = float(s)
        return None if v != v else v
    except (ValueError, TypeError):
        return None


def _ranks(vs):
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


def spearman(xs, ys):
    if len(xs) < 3 or len(xs) != len(ys):
        return float("nan")
    rx, ry = _ranks(xs), _ranks(ys)
    return pearson(rx, ry)


def pearson(xs, ys):
    n = len(xs)
    if n < 2 or n != len(ys):
        return float("nan")
    mx, my = sum(xs) / n, sum(ys) / n
    num = sum((a - mx) * (b - my) for a, b in zip(xs, ys))
    dx = math.sqrt(sum((a - mx) ** 2 for a in xs))
    dy = math.sqrt(sum((b - my) ** 2 for b in ys))
    if dx == 0 or dy == 0:
        return float("nan")
    return num / (dx * dy)


# ----------------------------------------------------------------------------- aggregate

def cmd_aggregate(args):
    rows = []
    with open(args.replay_csv, newline="") as fh:
        for row in csv.DictReader(fh):
            rows.append(row)
    if not rows:
        print(f"aggregate: {args.replay_csv} пуст", file=sys.stderr)
        return 1

    means = {}
    for col in METRIC_COLS:
        vals = [v for v in (_to_float(r.get(col)) for r in rows) if v is not None]
        means[col] = statistics.mean(vals) if vals else float("nan")

    out = Path(args.out)
    header = ["config", "scenario", "n_ticks"] + METRIC_COLS
    new_file = not out.exists()
    with open(out, "a", newline="") as fh:
        writer = csv.writer(fh)
        if new_file:
            writer.writerow(header)
        writer.writerow([args.config, args.scenario, len(rows)]
                        + [means[c] for c in METRIC_COLS])
    print(f"aggregate: {args.config}/{args.scenario} ({len(rows)} тиков) → {out}")
    return 0


# ----------------------------------------------------------------------------- correlate

def _load_join(stand_csv, thr_csv):
    stand = {}
    with open(stand_csv, newline="") as fh:
        for row in csv.DictReader(fh):
            key = (row["config"], row["scenario"])
            stand[key] = {c: _to_float(row.get(c)) for c in METRIC_COLS}
    thr = {}
    with open(thr_csv, newline="") as fh:
        for row in csv.DictReader(fh):
            key = (row["config"], row["scenario"])
            t = _to_float(row.get("throughput"))
            if t is not None:
                thr[key] = t
    points = []  # (config, scenario, throughput, {metric: value})
    for key, t in thr.items():
        if key in stand:
            points.append((key[0], key[1], t, stand[key]))
        else:
            print(f"  ⚠ нет стенд-метрик для {key} — пропуск", file=sys.stderr)
    return points


def _per_scenario_spearman(points, metric):
    by_scen = {}
    for cfg, scen, t, mv in points:
        by_scen.setdefault(scen, []).append((mv.get(metric), t))
    scen_corrs = {}
    for scen, pairs in by_scen.items():
        pairs = [(m, t) for m, t in pairs if m is not None]
        if len(pairs) >= 3:
            xs = [p[0] for p in pairs]
            ys = [p[1] for p in pairs]
            sc = spearman(xs, ys)
            if sc == sc:  # not NaN
                scen_corrs[scen] = sc
    mean_sc = statistics.mean(scen_corrs.values()) if scen_corrs else float("nan")
    return mean_sc, scen_corrs


def cmd_correlate(args):
    points = _load_join(args.stand, args.throughput)
    if len(points) < 3:
        print(f"correlate: только {len(points)} сопоставленных точек — мало для корреляции",
              file=sys.stderr)
        return 1

    configs = sorted({p[0] for p in points})
    scenarios = sorted({p[1] for p in points})
    print(f"\n=== EPIBTX metric ↔ throughput correlation ===")
    print(f"configs ({len(configs)}): {', '.join(configs)}")
    print(f"scenarios ({len(scenarios)}): {', '.join(scenarios)}")
    print(f"pooled points: {len(points)}\n")

    results = []
    for metric in PREDICTOR_COLS:
        xs = [p[3].get(metric) for p in points]
        ys = [p[2] for p in points]
        pair = [(x, y) for x, y in zip(xs, ys) if x is not None]
        if len(pair) < 3:
            continue
        px = [a for a, _ in pair]
        py = [b for _, b in pair]
        pooled_sp = spearman(px, py)
        pooled_pe = pearson(px, py)
        mean_sc, scen_corrs = _per_scenario_spearman(points, metric)
        results.append((metric, mean_sc, pooled_sp, pooled_pe, scen_corrs))

    # Сортировка по |mean per-scenario Spearman| (сила монотонной связи, любой знак).
    results.sort(key=lambda r: (-(abs(r[1]) if r[1] == r[1] else -1)))

    hdr = f"{'metric':<30}{'perScen_Sp':>12}{'pooled_Sp':>11}{'pooled_Pe':>11}   per-scenario Spearman"
    print(hdr)
    print("-" * len(hdr))
    for metric, mean_sc, psp, ppe, scen_corrs in results:
        scen_str = "  ".join(f"{s}={scen_corrs[s]:+.2f}" for s in sorted(scen_corrs))
        anchor = " ◀ OLD" if metric == "old_score" else ""
        print(f"{metric:<30}{mean_sc:>12.3f}{psp:>11.3f}{ppe:>11.3f}   {scen_str}{anchor}")

    old = next((r for r in results if r[0] == "old_score"), None)
    if old and results:
        best = results[0]
        print(f"\nЛучшая по perScen_Sp: {best[0]} ({best[1]:+.3f}) vs old_score "
              f"({old[1]:+.3f}); Δ={abs(best[1]) - abs(old[1]):+.3f}")

    _antigaming(points, results, args.base_config, args.bad_config)
    return 0


def _antigaming(points, results, base_cfg, bad_cfg):
    print(f"\n=== anti-gaming: ранжирует ли метрика '{bad_cfg}' НИЖЕ '{base_cfg}'? ===")
    print(f"(throughput у '{bad_cfg}' должен быть < '{base_cfg}'; метрика должна "
          f"предсказывать это по своему знаку корреляции)")
    by = {}
    for cfg, scen, t, mv in points:
        by.setdefault(scen, {})[cfg] = (t, mv)
    scen_with_pair = [s for s, d in by.items() if base_cfg in d and bad_cfg in d]
    if not scen_with_pair:
        print(f"  ⚠ нет сценариев, где есть оба конфига '{base_cfg}' и '{bad_cfg}'")
        return
    hdr = f"{'metric':<30}{'sign':>5}{'pass/total':>12}   per-scenario (base→bad)"
    print(hdr)
    print("-" * len(hdr))
    for metric, mean_sc, psp, ppe, scen_corrs in results:
        if mean_sc != mean_sc or mean_sc == 0:
            continue
        sign = 1.0 if mean_sc > 0 else -1.0  # +: больше=лучше; −: больше=хуже
        passes, total, detail = 0, 0, []
        for scen in sorted(scen_with_pair):
            t_base, mv_base = by[scen][base_cfg]
            t_bad, mv_bad = by[scen][bad_cfg]
            vb = mv_base.get(metric)
            vd = mv_bad.get(metric)
            if vb is None or vd is None or t_base == t_bad:
                continue
            total += 1
            # эталон: base лучше bad (т.к. throughput base > bad) → метрика-предиктор
            # должна давать sign*(value_base - value_bad) > 0.
            ok = sign * (vb - vd) > 0
            passes += int(ok)
            detail.append(f"{scen}:{'OK' if ok else 'XX'}")
        if total:
            mark = "✓" if passes == total else ("~" if passes > total / 2 else "✗FAIL")
            print(f"{metric:<30}{('+' if sign > 0 else '−'):>5}{f'{passes}/{total}':>12}   "
                  f"{'  '.join(detail)} {mark}")


def main():
    ap = argparse.ArgumentParser(description="EPIBTX stand-metric ↔ throughput correlation")
    sub = ap.add_subparsers(dest="cmd", required=True)

    a = sub.add_parser("aggregate", help="усреднить per-snapshot replay CSV → строка stand_metrics.csv")
    a.add_argument("replay_csv", help="logs/epibtx_replay_*/replay_<group>_<scenario>_<label>.csv")
    a.add_argument("--config", required=True, help="имя конфига (напр. base, gate, passes1)")
    a.add_argument("--scenario", required=True, help="имя сценария (напр. fulfill-B, tunnel_10)")
    a.add_argument("--out", default="stand_metrics.csv", help="куда дописать (default stand_metrics.csv)")
    a.set_defaults(func=cmd_aggregate)

    c = sub.add_parser("correlate", help="Spearman+Pearson метрик vs throughput")
    c.add_argument("--stand", required=True, help="stand_metrics.csv (config,scenario,<метрики>)")
    c.add_argument("--throughput", required=True, help="throughput.csv (config,scenario,throughput)")
    c.add_argument("--base-config", default="base", help="имя референс-конфига (default base)")
    c.add_argument("--bad-config", default="gate", help="имя 'плохого' gameable-конфига (default gate)")
    c.set_defaults(func=cmd_correlate)

    args = ap.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
