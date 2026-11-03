#!/usr/bin/env python3
"""Диагностика stuck-карманов из out_*.json (actualPaths, header'ы стале).

Реконструкция позиций интегрированием действий (порт heatmap accumulate_agent):
0=E 1=S 2=W 3=N; R=+1, C=+3 (mod 4); F/R/C = amc тиков прогресса, W пауза.
Ищет стрики без смены позиции >= --min-streak, кластеризует по соседству/времени.

Запуск: python3 diag_stuck.py <out.json> [--min-streak 300] [--top 12]
"""
import json
import re
import sys
from collections import defaultdict

CHUNK_RE = re.compile(r"\[\(([-\d]+),([-\d]+),([-\d]+),([-\d]+),([-\d]+)\):\(([^)]*)\)\]")
DELTAS = {0: (0, 1), 1: (1, 0), 2: (0, -1), 3: (-1, 0)}


def parse_stream(path_str):
    actions = []
    for m in CHUNK_RE.finditer(path_str):
        body = m.group(6)
        if not body:
            continue
        for tok in body.split(','):
            tok = tok.strip()
            if not tok:
                continue
            act, cnt = tok.split()
            actions.extend(act * int(cnt))
    return actions


def integrate(start_row, start_col, start_dir, actions, amc):
    row, col, direction = start_row, start_col, start_dir
    progress = 0
    current = None
    positions = [(row, col)]
    for act in actions:
        if act == 'W':
            positions.append((row, col))
            continue
        if current is None or current != act:
            if progress > 0 and current is not None and current != act:
                progress = 0
            current = act
        progress += 1
        if progress >= amc:
            if act == 'F':
                dr, dc = DELTAS[direction]
                row += dr
                col += dc
            elif act == 'R':
                direction = (direction + 1) % 4
            elif act == 'C':
                direction = (direction + 3) % 4
            progress = 0
            current = None
        positions.append((row, col))
    return positions


def main():
    fn = sys.argv[1]
    min_streak = int(sys.argv[sys.argv.index('--min-streak') + 1]) if '--min-streak' in sys.argv else 300
    top = int(sys.argv[sys.argv.index('--top') + 1]) if '--top' in sys.argv else 12
    with open(fn) as f:
        data = json.load(f)
    amc_raw = data.get('agentMaxCounter', 5)
    paths = data['actualPaths']
    streaks = []
    pos_by_agent = {}
    for agent, path_str in enumerate(paths):
        m = CHUNK_RE.search(path_str)
        if not m:
            continue
        start_row, start_col, start_dir = int(m.group(2)), int(m.group(3)), int(m.group(4))
        amc = amc_raw[agent] if isinstance(amc_raw, list) else amc_raw
        actions = parse_stream(path_str)
        positions = integrate(start_row, start_col, start_dir, actions, amc)
        pos_by_agent[agent] = positions
        run_start = 0
        for t in range(1, len(positions) + 1):
            if t == len(positions) or positions[t] != positions[run_start]:
                if t - run_start >= min_streak:
                    streaks.append((t - run_start, agent, positions[run_start], run_start, t))
                run_start = t
    streaks.sort(reverse=True)
    print(f"{fn.split('/')[-1]}")
    print(f"agents={len(paths)} streaks>={min_streak}: {len(streaks)}")
    for length, agent, cell, t0, t1 in streaks[:top]:
        print(f"  agent {agent:5} cell {cell} ticks [{t0},{t1}) len={length}")
    clusters = []
    used = set()
    for i, (length, agent, cell, t0, t1) in enumerate(streaks):
        if i in used:
            continue
        group = [(agent, cell, t0, t1, length)]
        used.add(i)
        for j in range(i + 1, len(streaks)):
            if j in used:
                continue
            l2, a2, c2, s2, e2 = streaks[j]
            near = abs(cell[0] - c2[0]) + abs(cell[1] - c2[1]) <= 2
            overlap = min(t1, e2) - max(t0, s2) > 100
            if near and overlap:
                group.append((a2, c2, s2, e2, l2))
                used.add(j)
        if len(group) >= 2:
            clusters.append(group)
    print(f"\nadjacent clusters (standoff candidates): {len(clusters)}")
    for group in clusters[:6]:
        print("  cluster:")
        for agent, cell, t0, t1, length in group:
            print(f"    agent {agent:5} cell {cell} [{t0},{t1}) len={length}")


if __name__ == '__main__':
    main()
