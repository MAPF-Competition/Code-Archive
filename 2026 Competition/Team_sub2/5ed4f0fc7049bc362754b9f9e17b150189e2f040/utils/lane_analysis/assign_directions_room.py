#!/usr/bin/env python3
"""Assign a preferred travel direction to each doorway cell of the
room-64-64-16 map.

SESSION 11 RESULT: paired-doorway directional bias does NOT help room.
Tested at penalty=32 → -33% (catastrophic) and penalty=4 → flat with
high variance (room baseline std ~16 over 4 runs at 250 agents).
Mechanism doesn't transfer from warehouse: doors are 1-cell bottlenecks
not corridors, and even modest one-way penalties force inter-room
detours that cost more than the head-on collision avoidance saves.
The script is kept as a record of the attempt — DO NOT regenerate
.dirs from it without re-validating that the search-cpp penalty
constant is small AND the contest scorer agrees.

Strategy: pair adjacent doorways between the same two rooms.
  - 2+ doors between rooms A and B → split: lower-index door gets one
    direction, higher-index door gets the opposite. Both rooms still
    connect bidirectionally, but the traffic is spatially separated.
  - 1 door between two rooms → leave bidirectional (no bias). Penalising
    a sole doorway would force agents to detour through other rooms,
    which is brutal at high density.

Only doorway cells themselves get a direction code. All other free cells
stay at DIR_NONE — agents inside rooms move freely. The wrong-way A*
penalty (session 8) then routes each agent to the door that matches its
intended direction.

Output binary format matches lanes.cpp::try_load_dirs:
    uint32 rows
    uint32 cols
    uint32 count
    uint8  direction[count]

Direction codes (lanes.h):
    0 = no preference
    1 = east  (col+1)
    2 = south (row+1)
    3 = west  (col-1)
    4 = north (row-1)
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
    args = ap.parse_args()

    rows, cols, grid = read_map(args.map_file)
    assert rows == 64 and cols == 64, "tuned for room-64-64-16"

    walls_row = [0, 16, 32, 48]
    walls_col = [0, 16, 32, 48]

    dirs = [DIR_NONE] * (rows * cols)

    def col_segment(c):
        for i in range(len(walls_col)):
            lo = walls_col[i] + 1
            hi = walls_col[i+1] - 1 if i+1 < len(walls_col) else cols - 1
            if lo <= c <= hi:
                return i
        return -1

    def row_segment(r):
        for i in range(len(walls_row)):
            lo = walls_row[i] + 1
            hi = walls_row[i+1] - 1 if i+1 < len(walls_row) else rows - 1
            if lo <= r <= hi:
                return i
        return -1

    paired_doors = 0
    solo_doors = 0

    # Horizontal walls — doors at (wr, c) connect room above (rows<wr) and
    # room below (rows>wr). Pair by column segment.
    for wr in walls_row:
        bins = {}
        for c in range(cols):
            if grid[wr][c] == '.':
                seg = col_segment(c)
                if seg >= 0:
                    bins.setdefault(seg, []).append(c)
        for seg, doors in bins.items():
            doors.sort()
            if len(doors) >= 2:
                # Pair them — lower-col door = SOUTH (down), higher = NORTH (up).
                # Use first and last of the list when more than 2; bias all in
                # between as NONE (let A* pick).
                dirs[wr * cols + doors[0]] = DIR_SOUTH
                dirs[wr * cols + doors[-1]] = DIR_NORTH
                paired_doors += 2
            else:
                solo_doors += 1

    # Vertical walls — pair by row segment.
    for wc in walls_col:
        bins = {}
        for r in range(rows):
            if grid[r][wc] == '.':
                seg = row_segment(r)
                if seg >= 0:
                    bins.setdefault(seg, []).append(r)
        for seg, doors in bins.items():
            doors.sort()
            if len(doors) >= 2:
                dirs[doors[0] * cols + wc] = DIR_EAST
                dirs[doors[-1] * cols + wc] = DIR_WEST
                paired_doors += 2
            else:
                solo_doors += 1

    cnts = [0] * 5
    for d in dirs:
        cnts[d] += 1
    print(f"direction stats: NONE={cnts[0]} E={cnts[1]} S={cnts[2]} W={cnts[3]} N={cnts[4]}", file=sys.stderr)
    print(f"paired doors: {paired_doors}   solo (left bidir): {solo_doors}", file=sys.stderr)

    with open(args.output_bin, "wb") as f:
        f.write(struct.pack("<III", rows, cols, rows * cols))
        f.write(bytes(dirs))
    print(f"wrote {args.output_bin}", file=sys.stderr)


if __name__ == "__main__":
    main()
