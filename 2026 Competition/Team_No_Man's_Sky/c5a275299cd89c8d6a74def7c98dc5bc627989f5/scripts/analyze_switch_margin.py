#!/usr/bin/env python3
"""Свод switch-margin свипа (2 прогона) на EPIBTX(4) SYNC / группа ab.

Читает 1-2 CSV (r1, r2), парсит margin из planner-label
(`scheduler_reassign_switch_margin_pct=<N>`), усредняет finished по прогонам,
печатает per-scenario Δ% vs margin=0, between-run разброс на базе, и агрегаты
по map-семействам. Правило проекта: 2 прогона, явно сообщить шум.

Usage: python3 scripts/analyze_switch_margin.py r1.csv [r2.csv]
"""
from __future__ import annotations

import csv
import re
import sys
from collections import defaultdict
from statistics import mean, median

ORDER = ['maze-A','maze-A-1','maze-A-2','maze-A-3','maze-A-4',
         'maze-B','maze-B-1','maze-B-2','maze-B-3','maze-B-4',
         'room-A','room-A-1','room-A-2','room-A-3','room-A-4',
         'room-B','room-B-1','room-B-2','room-B-3','room-B-4']
MARGINS = ['0','5','10','20','40']
_M = re.compile(r'switch_margin_pct=(\d+)')


def load(path):
    d = {}
    for r in csv.DictReader(open(path)):
        m = _M.search(r['planner type'])
        if m:
            d[(r['scenario'], m.group(1))] = int(r['finished tasks'])
    return d


def main() -> int:
    runs = [load(p) for p in sys.argv[1:]]
    if not runs:
        print('usage: analyze_switch_margin.py r1.csv [r2.csv]'); return 1

    def avg(s, m):
        vals = [run[(s, m)] for run in runs if (s, m) in run]
        return mean(vals) if vals else None

    print(f'runs: {len(runs)}   (finished усреднён по прогонам)')
    print(f"{'test':>10}|{'base':>7}{'r-spread':>9}|{'m5':>7}{'m10':>7}{'m20':>7}{'m40':>7} | best")
    deltas = {m: [] for m in MARGINS[1:]}
    fam = defaultdict(lambda: defaultdict(list))  # family -> margin -> [finished]
    for s in ORDER:
        b = avg(s, '0')
        if b is None:
            continue
        # between-run spread on the base cell
        bvals = [run[(s,'0')] for run in runs if (s,'0') in run]
        spread = f'{100*(max(bvals)-min(bvals))/min(bvals):.0f}%' if len(bvals) > 1 and min(bvals) else '-'
        cells = []
        for m in MARGINS[1:]:
            v = avg(s, m)
            dl = 100*(v-b)/b if b else 0
            deltas[m].append(dl)
            cells.append(f'{dl:>+6.1f}')
        best = max(MARGINS, key=lambda m: avg(s, m) if avg(s, m) is not None else -1)
        family = s.split('-')[0] + '-' + s.split('-')[1][0]  # maze-A / room-B ...
        fam2 = s[:4]  # maze / room
        for m in MARGINS:
            fam[fam2][m].append(avg(s, m))
        print(f"{s:>10}|{b:>7.0f}{spread:>9}|{cells[0]}{cells[1]}{cells[2]}{cells[3]} | m{best}")

    print('\n=== aggregate Δ% vs margin=0 (per-scenario нормировка) ===')
    for m in MARGINS[1:]:
        ds = deltas[m]
        print(f'  margin={m:>2}: mean={mean(ds):+.2f}%  median={median(ds):+.2f}%  '
              f'wins(>+0.5%)={sum(1 for x in ds if x>0.5)}/{len(ds)}  '
              f'losses(<-0.5%)={sum(1 for x in ds if x<-0.5)}/{len(ds)}')

    print('\n=== по семействам (Σfinished, Δ% vs base) ===')
    for f2 in ('maze','room'):
        base = sum(fam[f2]['0'])
        line = f'  {f2}: base={base:.0f}'
        for m in MARGINS[1:]:
            tot = sum(fam[f2][m])
            line += f'  m{m}={100*(tot-base)/base:+.1f}%'
        print(line)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
