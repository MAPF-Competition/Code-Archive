#!/usr/bin/env python3
"""Assign a preferred travel direction to each cell of a warehouse map.

Reads the topology JSON from extract_warehouse_topology.py and outputs a
binary file mapping each cell index to a direction code:
    0 = no preference
    1 = east   (col+1)
    2 = south  (row+1)
    3 = west   (col-1)
    4 = north  (row-1)

Strategy for warehouse_long_corridor_large:
  - Horizontal corridor rows alternate east / west by index in sorted
    corridor-row list. Top-most corridor flows east; next flows west;
    etc.
  - Vertical corridor cols alternate south / north similarly.
  - Off-corridor cells have no preference (0).

The binary format mirrors the lanes file:
    uint32 rows
    uint32 cols
    uint32 count    (= rows * cols)
    uint8  direction[count]
"""

import argparse
import json
import struct
import sys


DIR_NONE  = 0
DIR_EAST  = 1
DIR_SOUTH = 2
DIR_WEST  = 3
DIR_NORTH = 4


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("topology_json", type=str)
    ap.add_argument("output_bin", type=str)
    args = ap.parse_args()

    with open(args.topology_json) as f:
        topo = json.load(f)
    rows = topo["rows"]
    cols = topo["cols"]
    h_corridor_rows = topo["distinct_corridor_rows"]
    v_corridor_cols = topo["distinct_corridor_cols"]

    # Initialise all cells with no preference.
    dirs = [DIR_NONE] * (rows * cols)

    # Alternate east/west by index in the sorted h-corridor list. The
    # warehouse's structure has corridor rows clustered in the shelf
    # band; alternating by adjacency naturally produces opposite flow on
    # adjacent corridors, which is the classic conflict-free pattern.
    for i, r in enumerate(h_corridor_rows):
        flow = DIR_EAST if (i % 2 == 0) else DIR_WEST
        # Apply to each horizontal corridor segment in this row.
        for hc in topo["horizontal_corridors"]:
            if hc["row"] != r:
                continue
            for c in range(hc["col_start"], hc["col_end"] + 1):
                # Don't overwrite if the cell is already a vertical
                # corridor (intersection — leave as 0 so neither bias
                # dominates).
                cell = r * cols + c
                if dirs[cell] == DIR_NONE:
                    dirs[cell] = flow

    # Alternate south/north by index in sorted v-corridor list.
    for j, c in enumerate(v_corridor_cols):
        flow = DIR_SOUTH if (j % 2 == 0) else DIR_NORTH
        for vc in topo["vertical_corridors"]:
            if vc["col"] != c:
                continue
            for r in range(vc["row_start"], vc["row_end"] + 1):
                cell = r * cols + c
                # If this cell already has a horizontal flow assigned,
                # it's an intersection — clear to NONE (neither bias).
                if dirs[cell] in (DIR_EAST, DIR_WEST):
                    dirs[cell] = DIR_NONE
                elif dirs[cell] == DIR_NONE:
                    dirs[cell] = flow

    # Stats
    cnts = [0, 0, 0, 0, 0]
    for d in dirs:
        cnts[d] += 1
    print(f"direction stats: NONE={cnts[0]} E={cnts[1]} S={cnts[2]} "
          f"W={cnts[3]} N={cnts[4]}", file=sys.stderr)

    # Write binary
    with open(args.output_bin, "wb") as f:
        f.write(struct.pack("<III", rows, cols, rows * cols))
        f.write(bytes(dirs))
    print(f"wrote {args.output_bin}", file=sys.stderr)


if __name__ == "__main__":
    main()
