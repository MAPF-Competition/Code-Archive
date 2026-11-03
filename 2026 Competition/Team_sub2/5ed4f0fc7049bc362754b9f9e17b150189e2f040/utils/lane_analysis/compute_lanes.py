#!/usr/bin/env python3
"""Compute per-cell lane scores via sampled betweenness centrality.

Reads an octile .map file, samples K random pairs of free cells, computes
shortest paths via BFS, increments per-cell counters along each path,
emits a binary file mapping cell index → uint32 lane score.

The runtime planner (default_planner/lacam_true.cpp) loads the file at
initialize() and uses the score as a tiebreak in funcPIBT — cells that
sit on more "shortest paths between things" are preferred when h is tied.
This biases agents toward established highways without committing them
to any specific route.

Binary file format (little-endian):
    uint32 rows
    uint32 cols
    uint32 scores[rows * cols]    # cell index = row * cols + col
"""

import argparse
import os
import random
import struct
import sys
from collections import deque
from pathlib import Path


def read_map(path):
    """Return (rows, cols, free_mask) where free_mask[i] is True for free cells."""
    with open(path) as f:
        lines = f.read().splitlines()
    # Parse header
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
    free = [False] * (rows * cols)
    for r in range(rows):
        row = lines[body_start + r]
        for c in range(cols):
            ch = row[c] if c < len(row) else '@'
            # Per the kit: '@' is wall, everything else is free.
            free[r * cols + c] = (ch != '@')
    return rows, cols, free


def neighbors(cell, rows, cols, free):
    r, c = divmod(cell, cols)
    out = []
    if r > 0 and free[cell - cols]: out.append(cell - cols)
    if r < rows - 1 and free[cell + cols]: out.append(cell + cols)
    if c > 0 and free[cell - 1]: out.append(cell - 1)
    if c < cols - 1 and free[cell + 1]: out.append(cell + 1)
    return out


def bfs_parents(source, rows, cols, free):
    """BFS from source. Returns parent[cell] = previous cell on shortest path."""
    parent = [-2] * (rows * cols)
    parent[source] = -1
    q = deque([source])
    while q:
        u = q.popleft()
        for v in neighbors(u, rows, cols, free):
            if parent[v] == -2:
                parent[v] = u
                q.append(v)
    return parent


def compute_lanes(rows, cols, free, samples=400, seed=0):
    """Return scores[cell] = number of sampled shortest paths passing through it."""
    rng = random.Random(seed)
    free_cells = [i for i, f in enumerate(free) if f]
    n_free = len(free_cells)
    if n_free < 2:
        return [0] * (rows * cols)
    scores = [0] * (rows * cols)

    # Sample sources (re-use the BFS for many targets — much cheaper than
    # sampling pairs).
    n_sources = min(samples, n_free)
    sources = rng.sample(free_cells, n_sources)
    print(f"  free cells: {n_free}, sources: {n_sources}", file=sys.stderr)

    # For each source, pick a random subset of targets, count cells along
    # each shortest path.
    n_targets_per_source = max(8, min(64, n_free // 100))
    print(f"  targets per source: {n_targets_per_source}", file=sys.stderr)

    for si, source in enumerate(sources):
        if si % 50 == 0:
            print(f"  source {si}/{n_sources}", file=sys.stderr)
        parent = bfs_parents(source, rows, cols, free)
        targets = rng.sample(free_cells, n_targets_per_source)
        for target in targets:
            if target == source or parent[target] == -2:
                continue
            # Walk back from target to source, increment intermediate cells.
            cur = parent[target]
            while cur != -1 and cur != source:
                scores[cur] += 1
                cur = parent[cur]

    return scores


def write_binary(out_path, rows, cols, scores):
    with open(out_path, "wb") as f:
        f.write(struct.pack("<III", rows, cols, rows * cols))
        f.write(struct.pack(f"<{rows * cols}I", *scores))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input_map", type=str)
    ap.add_argument("output_bin", type=str)
    ap.add_argument("--samples", type=int, default=400)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    rows, cols, free = read_map(args.input_map)
    print(f"map {args.input_map}: {rows}x{cols}", file=sys.stderr)
    scores = compute_lanes(rows, cols, free, samples=args.samples, seed=args.seed)
    write_binary(args.output_bin, rows, cols, scores)

    # Stats
    nz = [s for s in scores if s > 0]
    if nz:
        print(f"non-zero cells: {len(nz)} / {len(scores)}", file=sys.stderr)
        print(f"max score: {max(nz)}", file=sys.stderr)
        print(f"median non-zero: {sorted(nz)[len(nz)//2]}", file=sys.stderr)
    print(f"wrote {args.output_bin}", file=sys.stderr)


if __name__ == "__main__":
    main()
