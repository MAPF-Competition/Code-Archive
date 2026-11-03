#!/usr/bin/env python3
"""Строгая проверка directed-связности ГЛАВНОЙ компоненты iron по GG-дампу.

Cell-граф: ребро u→v(dir d) существует, если FW-вес (u, dir=d) != 'x' и сосед
свободен (повороты в дампе свободны → cell-абстракция корректна). Проверяем
forward- и backward-достижимость от сида главной компоненты: обе покрывают всю
компоненту ⇔ компонента сильно связна (агент отовсюду доедет куда угодно).
"""
import collections
import sys

import numpy as np

MAP_PATH = "example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map"
GG_PATH = sys.argv[1] if len(sys.argv) > 1 else \
    "gg_viz/scene_mp_2p_01_lanes2/scene_mp_2p_01_sides_dirs_gg.txt"

lines = open(MAP_PATH).read().splitlines()
grid = lines[lines.index("map") + 1:]
rows, cols = len(grid), len(grid[0])
free = np.array([[ch in ".G" for ch in row] for row in grid], dtype=bool)

with open(GG_PATH) as handle:
    for line in handle:
        if line.strip() == "GG":
            break
    dims = handle.readline().split()
    assert (int(dims[0]), int(dims[1])) == (rows, cols), dims
    fw_open = np.zeros((4, rows, cols), dtype=bool)
    for direction in range(4):
        for action in range(4):
            tokens = np.array(handle.readline().split())
            if action == 0:
                fw_open[direction] = ((tokens != "x") & (tokens != "0")).reshape(rows, cols)

DIR_VECTORS = [(0, 1), (1, 0), (0, -1), (-1, 0)]  # E, S, W, N

seen = np.zeros((rows, cols), dtype=bool)
components = []
for r in range(rows):
    for c in range(cols):
        if free[r, c] and not seen[r, c]:
            queue = collections.deque([(r, c)])
            seen[r, c] = True
            cells = []
            while queue:
                cr, cc = queue.popleft()
                cells.append((cr, cc))
                for dr, dc in DIR_VECTORS:
                    nr, nc = cr + dr, cc + dc
                    if 0 <= nr < rows and 0 <= nc < cols and free[nr, nc] and not seen[nr, nc]:
                        seen[nr, nc] = True
                        queue.append((nr, nc))
            components.append(cells)
components.sort(key=len, reverse=True)
main = components[0]
main_mask = np.zeros((rows, cols), dtype=bool)
for r, c in main:
    main_mask[r, c] = True
print(f"components={len(components)} main={len(main)}")


def directed_bfs(seed, forward):
    reached = np.zeros((rows, cols), dtype=bool)
    reached[seed] = True
    queue = collections.deque([seed])
    while queue:
        r, c = queue.popleft()
        for d, (dr, dc) in enumerate(DIR_VECTORS):
            if forward:
                nr, nc = r + dr, c + dc
                ok = 0 <= nr < rows and 0 <= nc < cols and free[nr, nc] and fw_open[d, r, c]
            else:
                nr, nc = r - dr, c - dc
                ok = 0 <= nr < rows and 0 <= nc < cols and free[nr, nc] and fw_open[d, nr, nc]
            if ok and not reached[nr, nc]:
                reached[nr, nc] = True
                queue.append((nr, nc))
    return reached


seed = main[0]
fwd = directed_bfs(seed, forward=True)
bwd = directed_bfs(seed, forward=False)
fwd_missing = int((main_mask & ~fwd).sum())
bwd_missing = int((main_mask & ~bwd).sum())
print(f"main-comp: forward-unreachable={fwd_missing} backward-unreachable={bwd_missing}")
if fwd_missing == 0 and bwd_missing == 0:
    print("OK: главная компонента СИЛЬНО СВЯЗНА под one-way GG")
else:
    bad = np.argwhere(main_mask & (~fwd | ~bwd))
    print("BAD cells (first 20):", [tuple(x) for x in bad[:20]])
