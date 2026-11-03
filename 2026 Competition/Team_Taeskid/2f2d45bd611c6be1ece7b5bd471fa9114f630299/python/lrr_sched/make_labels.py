"""
make_labels.py — build congestion training data from a C++ default run's output.json.

We replay each agent's actualPaths tick-by-tick to recover per-tick positions and
the action taken. Then, on a coarse ZxZ zone grid, for sampled ticks we record:
  feature  = per-zone agent density at tick t  (occupancy_grid)
  label    = per-zone congestion at tick t      = (#wait-actions in zone)/(agents in zone)
A zone where many agents are waiting is congested; the scheduler should avoid
routing more tasks there. Output: rows of [feat(Z*Z) | label(Z*Z)] float32.

Usage: python -m lrr_sched.make_labels <output.json> <map_file> <out.bin> [stride]
"""
import json
import re
import sys

import numpy as np

from lrr_sched.congestion import ZONES, zone_of, occupancy_grid

SEG_RE = re.compile(r"\((\d+),(\d+),(\d+),(\d+),(\d+)\):\(([^)]*)\)")
DELTA = {0: 1, 1: None, 2: -1, 3: None}   # filled per cols


def load_map(path):
    rows = cols = 0
    grid = []
    started = False
    for line in open(path):
        line = line.rstrip("\n")
        if line.startswith("height"):
            rows = int(line.split()[1])
        elif line.startswith("width"):
            cols = int(line.split()[1])
        elif line.startswith("map"):
            started = True
        elif started:
            grid.append(line)
    flat = []
    for r in range(rows):
        row = grid[r] if r < len(grid) else ""
        for c in range(cols):
            ch = row[c] if c < len(row) else "@"
            flat.append(0 if ch in ".ES" else 1)
    return flat, rows, cols


def replay(path_str, cols):
    """Return per_tick list of (loc, is_wait)."""
    per_tick = []
    for m in SEG_RE.finditer(path_str):
        t0, r, c, ori, _ = (int(x) for x in m.groups()[:5])
        ops = m.group(6)
        loc = r * cols + c
        while len(per_tick) < t0:
            per_tick.append((loc, True))
        for tok in ops.split(","):
            tok = tok.strip()
            if not tok:
                continue
            a, dur = tok.split()
            dur = int(dur)
            is_wait = (a == "W")
            for _ in range(dur):
                per_tick.append((loc, is_wait))
            if a == "F":
                if ori == 0: loc += 1
                elif ori == 1: loc += cols
                elif ori == 2: loc -= 1
                elif ori == 3: loc -= cols
            elif a == "R":
                ori = (ori + 1) % 4
            elif a == "C":
                ori = (ori + 3) % 4
    return per_tick


def main():
    out_json, map_file, out_bin = sys.argv[1], sys.argv[2], sys.argv[3]
    stride = int(sys.argv[4]) if len(sys.argv) > 4 else 20
    d = json.load(open(out_json))
    flat, rows, cols = load_map(map_file)
    n = d["teamSize"]
    makespan = d["makespan"]
    paths = [replay(d["actualPaths"][i], cols) for i in range(n)]

    Z = ZONES
    rows_out = []
    for t in range(0, makespan, stride):
        locs = []
        wait_in_zone = np.zeros(Z * Z, dtype=np.float32)
        cnt_in_zone = np.zeros(Z * Z, dtype=np.float32)
        for i in range(n):
            if t < len(paths[i]):
                loc, is_wait = paths[i][t]
                locs.append(loc)
                z = zone_of(loc, cols, rows, Z)
                cnt_in_zone[z] += 1.0
                if is_wait:
                    wait_in_zone[z] += 1.0
        if not locs:
            continue
        feat = occupancy_grid(locs, cols, rows, Z)
        label = np.where(cnt_in_zone > 0, wait_in_zone / np.maximum(cnt_in_zone, 1), 0.0)
        rows_out.append(np.concatenate([feat, label]).astype(np.float32))

    arr = np.stack(rows_out) if rows_out else np.empty((0, 2 * Z * Z), dtype=np.float32)
    arr.tofile(out_bin)
    msg = f"labels rows={len(arr)} dim={arr.shape[1] if len(arr) else 0} (feat {Z*Z}+label {Z*Z})"
    open("data/labels_result.txt", "a").write(msg + " from " + out_json + "\n")
    print(msg)


if __name__ == "__main__":
    main()
