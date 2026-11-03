#!/usr/bin/env python3
"""Extract structural topology from a warehouse-style map.

Identifies:
  - Horizontal corridors (high-walkable rows bordered by walls)
  - Vertical corridors (high-walkable columns bordered by walls)
  - Pickup zones (E-marked cells, typically on top/bottom rows)
  - Dropoff zones (E-marked cells, typically on left margin)
  - Shelf cells (walled regions between corridors)

Outputs a JSON description for downstream lane-direction assignment.

Usage:
    python3 extract_warehouse_topology.py <map_file> <output_json>
"""

import argparse
import json
import sys
from pathlib import Path


CELL_WALL    = 1
CELL_FREE    = 2
CELL_SHELF_E = 3   # 'S' — shelf endpoint, walkable
CELL_PICKUP  = 4   # 'E' — endpoint marker
def cell_kind(ch):
    if ch == '@': return CELL_WALL
    if ch == 'S': return CELL_SHELF_E
    if ch == 'E': return CELL_PICKUP
    return CELL_FREE


def read_map(path):
    with open(path) as f:
        lines = f.read().splitlines()
    header = {}
    body_start = 0
    for i, line in enumerate(lines):
        if line.strip() == "map":
            body_start = i + 1
            break
        parts = line.split()
        if len(parts) == 2:
            header[parts[0]] = parts[1]
    rows = int(header["height"])
    cols = int(header["width"])
    grid = [[CELL_WALL] * cols for _ in range(rows)]
    for r in range(rows):
        row = lines[body_start + r] if body_start + r < len(lines) else ''
        for c in range(cols):
            ch = row[c] if c < len(row) else '@'
            grid[r][c] = cell_kind(ch)
    return rows, cols, grid


def is_walkable(k):
    return k != CELL_WALL


def find_horizontal_corridors(rows, cols, grid, min_run=20):
    """A horizontal corridor row has a long run of walkable cells whose
    neighbours above/below are mostly walled (shelf rows above/below).
    Returns a list of dicts {row, col_start, col_end}.
    """
    corridors = []
    for r in range(rows):
        # Find runs of walkable cells in this row
        c = 0
        while c < cols:
            if not is_walkable(grid[r][c]):
                c += 1
                continue
            start = c
            while c < cols and is_walkable(grid[r][c]):
                c += 1
            end = c - 1  # inclusive
            run_len = end - start + 1
            if run_len < min_run:
                continue
            # Check if this run looks like a corridor — at least one of
            # row above or below has lots of walls/shelves.
            wall_count_above = 0
            wall_count_below = 0
            for cc in range(start, end + 1):
                if r > 0 and grid[r - 1][cc] in (CELL_WALL, CELL_SHELF_E):
                    wall_count_above += 1
                if r < rows - 1 and grid[r + 1][cc] in (CELL_WALL, CELL_SHELF_E):
                    wall_count_below += 1
            if max(wall_count_above, wall_count_below) > run_len * 0.4:
                corridors.append({"row": r, "col_start": start, "col_end": end})
    return corridors


def find_vertical_corridors(rows, cols, grid, min_run=20):
    """A vertical corridor column has a long run of walkable cells bordered
    by walls on left/right."""
    corridors = []
    for c in range(cols):
        r = 0
        while r < rows:
            if not is_walkable(grid[r][c]):
                r += 1
                continue
            start = r
            while r < rows and is_walkable(grid[r][c]):
                r += 1
            end = r - 1
            run_len = end - start + 1
            if run_len < min_run:
                continue
            wall_count_left = 0
            wall_count_right = 0
            for rr in range(start, end + 1):
                if c > 0 and grid[rr][c - 1] in (CELL_WALL, CELL_SHELF_E):
                    wall_count_left += 1
                if c < cols - 1 and grid[rr][c + 1] in (CELL_WALL, CELL_SHELF_E):
                    wall_count_right += 1
            if max(wall_count_left, wall_count_right) > run_len * 0.4:
                corridors.append({"col": c, "row_start": start, "row_end": end})
    return corridors


def find_pickup_zones(rows, cols, grid):
    """E-marked cells. We bucket them by location since they appear in
    clusters near pickup/dropoff stations."""
    cells = []
    for r in range(rows):
        for c in range(cols):
            if grid[r][c] == CELL_PICKUP:
                cells.append({"row": r, "col": c, "id": r * cols + c})
    return cells


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map_file", type=str)
    ap.add_argument("output_json", type=str)
    ap.add_argument("--min_corridor_run", type=int, default=20)
    args = ap.parse_args()

    rows, cols, grid = read_map(args.map_file)
    print(f"map: {rows} × {cols} = {rows * cols} cells", file=sys.stderr)

    # Stats
    counts = [0, 0, 0, 0, 0]
    for r in range(rows):
        for c in range(cols):
            counts[grid[r][c]] += 1
    print(f"  walls:        {counts[CELL_WALL]}", file=sys.stderr)
    print(f"  shelf-edges:  {counts[CELL_SHELF_E]}", file=sys.stderr)
    print(f"  pickup-marks: {counts[CELL_PICKUP]}", file=sys.stderr)
    print(f"  free:         {counts[CELL_FREE]}", file=sys.stderr)

    h_corridors = find_horizontal_corridors(rows, cols, grid, args.min_corridor_run)
    v_corridors = find_vertical_corridors(rows, cols, grid, args.min_corridor_run)
    pickup_cells = find_pickup_zones(rows, cols, grid)

    print(f"horizontal corridors: {len(h_corridors)}", file=sys.stderr)
    print(f"vertical corridors:   {len(v_corridors)}", file=sys.stderr)
    print(f"pickup/dropoff E:     {len(pickup_cells)}", file=sys.stderr)

    # Distinct corridor rows / cols
    h_rows = sorted(set(c["row"] for c in h_corridors))
    v_cols = sorted(set(c["col"] for c in v_corridors))
    print(f"distinct corridor rows: {len(h_rows)} — first 10: {h_rows[:10]}",
          file=sys.stderr)
    print(f"distinct corridor cols: {len(v_cols)} — first 10: {v_cols[:10]}",
          file=sys.stderr)

    out = {
        "rows": rows,
        "cols": cols,
        "horizontal_corridors": h_corridors,
        "vertical_corridors": v_corridors,
        "pickup_cells": pickup_cells,
        "distinct_corridor_rows": h_rows,
        "distinct_corridor_cols": v_cols,
    }
    with open(args.output_json, "w") as f:
        json.dump(out, f, indent=2)
    print(f"wrote {args.output_json}", file=sys.stderr)


if __name__ == "__main__":
    main()
