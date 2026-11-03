#!/usr/bin/env python3
"""Generate artificial directional 'highways' for the iron_harvest scene
map (scene_mp_2p_01).

The map is large open terrain (1912x1800, 64% free) without natural
corridors. We carve artificial highways:
  - Every HIGHWAY_ROW_STEP rows: alternate east/west bias
  - Every HIGHWAY_COL_STEP cols: alternate south/north bias
  - Off-highway cells: no preference

The intent is to create soft traffic patterns: agents prefer to
travel along highway rows (heading east or west depending on row
parity) and highway cols. This mirrors the warehouse approach but at
artificially-imposed geometry rather than corridor-derived.

Direction codes match lanes.h:
    0 = no preference
    1 = east   (col+1)
    2 = south  (row+1)
    3 = west   (col-1)
    4 = north  (row-1)
"""

import argparse
import struct
import sys


DIR_NONE  = 0
DIR_EAST  = 1
DIR_SOUTH = 2
DIR_WEST  = 3
DIR_NORTH = 4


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
    grid = []
    for r in range(rows):
        row = lines[body_start + r]
        grid.append(row.ljust(cols, '@'))
    return rows, cols, grid


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map_file", type=str)
    ap.add_argument("output_bin", type=str)
    ap.add_argument("--row-step", type=int, default=100,
                    help="Highway row interval (default 100)")
    ap.add_argument("--col-step", type=int, default=200,
                    help="Highway col interval (default 200)")
    args = ap.parse_args()

    rows, cols, grid = read_map(args.map_file)
    dirs = [DIR_NONE] * (rows * cols)

    # Highway rows: every row_step rows, alternating east/west.
    # Skip border rows that are mostly walls.
    print(f"Creating highway rows every {args.row_step} rows...")
    highway_row_idx = 0
    for r in range(args.row_step, rows - args.row_step, args.row_step):
        flow = DIR_EAST if (highway_row_idx % 2 == 0) else DIR_WEST
        cells_set = 0
        for c in range(cols):
            if grid[r][c] == '.':
                dirs[r * cols + c] = flow
                cells_set += 1
        if cells_set > 0:
            highway_row_idx += 1

    # Highway cols.
    print(f"Creating highway cols every {args.col_step} cols...")
    highway_col_idx = 0
    for c in range(args.col_step, cols - args.col_step, args.col_step):
        flow = DIR_SOUTH if (highway_col_idx % 2 == 0) else DIR_NORTH
        cells_set = 0
        for r in range(rows):
            if grid[r][c] == '.':
                # Don't overwrite existing horizontal highway cells —
                # treat intersections as neutral (no preference) so
                # neither bias dominates.
                if dirs[r * cols + c] in (DIR_EAST, DIR_WEST):
                    dirs[r * cols + c] = DIR_NONE
                elif dirs[r * cols + c] == DIR_NONE:
                    dirs[r * cols + c] = flow
                    cells_set += 1
        if cells_set > 0:
            highway_col_idx += 1

    cnts = [0] * 5
    for d in dirs:
        cnts[d] += 1
    print(f"direction stats: NONE={cnts[0]} E={cnts[1]} S={cnts[2]} W={cnts[3]} N={cnts[4]}", file=sys.stderr)

    with open(args.output_bin, "wb") as f:
        f.write(struct.pack("<III", rows, cols, rows * cols))
        f.write(bytes(dirs))
    print(f"wrote {args.output_bin}", file=sys.stderr)


if __name__ == "__main__":
    main()
