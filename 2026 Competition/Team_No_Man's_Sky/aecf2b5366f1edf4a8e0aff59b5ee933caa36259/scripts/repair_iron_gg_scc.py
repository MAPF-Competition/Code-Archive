#!/usr/bin/env python3
"""SCC-repair one-way GG-дампа: hard-блоки ('x' на FW), у которых хотя бы один
конец лежит ВНЕ гигантской SCC направленного cell-графа, смягчаются в soft-вес
(default 8). Итерируем до сильной связности главной компоненты. Пишет новый дамп.
"""
import collections

import numpy as np

MAP_PATH = "example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map"
GG_IN = "gg_viz/scene_mp_2p_01_lanes2/scene_mp_2p_01_sides_dirs_gg.txt"
GG_OUT = "gg_viz/scene_mp_2p_01_lanes2/scene_mp_2p_01_oneway_scc_gg.txt"
SOFT_WEIGHT = "8"

lines = open(MAP_PATH).read().splitlines()
grid = lines[lines.index("map") + 1:]
rows, cols = len(grid), len(grid[0])
free = np.array([[ch in ".G" for ch in row] for row in grid], dtype=bool)
DIR_VECTORS = [(0, 1), (1, 0), (0, -1), (-1, 0)]  # E, S, W, N

with open(GG_IN) as handle:
    header = []
    for line in handle:
        header.append(line)
        if line.strip() == "GG":
            break
    dims_line = handle.readline()
    planes = [handle.readline().split() for _ in range(16)]
planes = [np.array(p) for p in planes]
for p in planes:
    assert p.size == rows * cols, p.size

seen = np.zeros((rows, cols), dtype=bool)
main_mask = None
best = 0
for r in range(rows):
    for c in range(cols):
        if free[r, c] and not seen[r, c]:
            queue = collections.deque([(r, c)])
            seen[r, c] = True
            cells = [(r, c)]
            while queue:
                cr, cc = queue.popleft()
                for dr, dc in DIR_VECTORS:
                    nr, nc = cr + dr, cc + dc
                    if 0 <= nr < rows and 0 <= nc < cols and free[nr, nc] and not seen[nr, nc]:
                        seen[nr, nc] = True
                        queue.append((nr, nc))
                        cells.append((nr, nc))
            if len(cells) > best:
                best = len(cells)
                main_mask = np.zeros((rows, cols), dtype=bool)
                for cell in cells:
                    main_mask[cell] = True
                seed = cells[0]
print(f"main component: {best} cells")


def fw_open_planes():
    open_planes = np.zeros((4, rows, cols), dtype=bool)
    for direction in range(4):
        tokens = planes[direction * 4]
        open_planes[direction] = ((tokens != "x") & (tokens != "0")).reshape(rows, cols)
    return open_planes


def reach(fw_open, forward):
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


total_softened = 0
for iteration in range(10):
    fw_open = fw_open_planes()
    fwd = reach(fw_open, True)
    bwd = reach(fw_open, False)
    giant = fwd & bwd & main_mask
    outside = main_mask & ~giant
    print(f"iter {iteration}: giant_scc={int(giant.sum())} outside={int(outside.sum())}")
    if not outside.any():
        break
    def shifted(mask, dr, dc):
        out = np.zeros_like(mask)
        src_r = slice(max(0, dr), rows + min(0, dr))
        src_c = slice(max(0, dc), cols + min(0, dc))
        dst_r = slice(max(0, -dr), rows + min(0, -dr))
        dst_c = slice(max(0, -dc), cols + min(0, -dc))
        out[dst_r, dst_c] = mask[src_r, src_c]
        return out

    softened = 0
    for direction, (dr, dc) in enumerate(DIR_VECTORS):
        plane = planes[direction * 4].reshape(rows, cols)
        target_free = shifted(free, dr, dc)
        target_outside = shifted(outside, dr, dc)
        blocked = (plane == "x") & free & target_free
        needs_soft = blocked & (outside | target_outside)
        softened += int(needs_soft.sum())
        plane[needs_soft] = SOFT_WEIGHT
        planes[direction * 4] = plane.reshape(-1)
    total_softened += softened
    print(f"  softened {softened} edges")
    if softened == 0:
        print("  ничего смягчать — карман недостижим независимо от направлений?")
        break

fw_open = fw_open_planes()
fwd = reach(fw_open, True)
bwd = reach(fw_open, False)
missing = int((main_mask & ~(fwd & bwd)).sum())
hard_left = sum(int(((planes[d * 4] == "x")).sum()) for d in range(4))
print(f"final: main-comp non-SCC cells = {missing}, hard-blocked FW осталось {hard_left}, "
      f"смягчено всего {total_softened}")

with open(GG_OUT, "w") as out:
    out.writelines(header)
    out.write(dims_line)
    for plane in planes:
        out.write(" ".join(plane.tolist()))
        out.write("\n")
print(f"wrote {GG_OUT}")
