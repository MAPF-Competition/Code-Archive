#!/usr/bin/env python3
"""Render map topology PNGs + agent movement-occupancy heatmaps for the
Graph-Guidance research. Pure visualization (no sim/build). Outputs PNGs next
to this script for the research agents to read visually.

Maps: '.'/'G' = free, '@'/'T'/'O' = wall.
Heatmaps: reconstructed from _viewdata/<map>.json actualPaths (segments
  [(t,row,col,ori,_):(W n,F n,R n,C n,...)]); occupancy = agent-ticks per cell.
"""
import json
import re
import sys
from pathlib import Path

import numpy as np
from PIL import Image
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[4]
OUT = Path(__file__).resolve().parent

MAPS = {
    "simple":    "example_problems/simple.domain/maps/simple.map",
    "tunnel":    "example_problems/tunnel.domain/maps/tunnel.map",
    "maze":      "example_problems/maze.domain/maps/maze-32-32-2.map",
    "room":      "example_problems/room.domain/maps/room-64-64-16.map",
    "random64":  "example_problems/random64.domain/maps/random-64-64-10.map",
    "boston":    "example_problems/city.domain/maps/Boston_0_256.map",
    "warehouse": "example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map",
    "orz900d":   "example_problems/game.domain/maps/orz900d.map",
    "iron":      "example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map",
}
WALL = set("@TO")
SEG_RE = re.compile(r"\[\((\d+),(\d+),(\d+),(\d+),(\d+)\):\(([^)]*)\)\]")
# orientation 0=E,1=S,2=W,3=N  -> (drow, dcol)
DR = {0: 0, 1: 1, 2: 0, 3: -1}
DC = {0: 1, 1: 0, 2: -1, 3: 0}


def load_map(rel):
    lines = (ROOT / rel).read_text().splitlines()
    h = int(next(l for l in lines if l.startswith("height")).split()[1])
    w = int(next(l for l in lines if l.startswith("width")).split()[1])
    idx = lines.index("map") + 1
    grid = np.zeros((h, w), dtype=bool)  # True = wall
    for r in range(h):
        row = lines[idx + r] if idx + r < len(lines) else ""
        for c in range(w):
            ch = row[c] if c < len(row) else "@"
            grid[r, c] = ch in WALL
    return grid


def render_map(name, grid):
    h, w = grid.shape
    img = np.where(grid[..., None], np.uint8([40, 40, 50]), np.uint8([245, 245, 245]))
    im = Image.fromarray(img, "RGB")
    longest = max(h, w)
    if longest < 200:
        scale = max(1, 700 // longest)
        im = im.resize((w * scale, h * scale), Image.NEAREST)
    elif longest > 1600:
        scale = 1600 / longest
        im = im.resize((max(1, int(w * scale)), max(1, int(h * scale))), Image.NEAREST)
    path = OUT / f"map_{name}.png"
    im.save(path)
    free = int((~grid).sum())
    print(f"  map_{name}.png  {w}x{h}  free={free} ({100*free/(h*w):.0f}%)")


def occupancy_from_json(jpath, grid):
    d = json.load(open(jpath))
    h, w = grid.shape
    occ = np.zeros((h, w), dtype=np.float64)
    mc = int(d.get("agentMaxCounter", 10)) or 10
    paths = d["actualPaths"]
    for ap in paths:
        for m in SEG_RE.finditer(ap):
            _, r, c, o, _2, toks = m.groups()
            r, c, o = int(r), int(c), int(o)
            for tok in toks.split(","):
                tok = tok.strip()
                if not tok:
                    continue
                a, _, ns = tok.partition(" ")
                n = int(ns) if ns else mc
                if a == "F":
                    for _ in range(max(1, n // mc)):
                        nr, nc = r + DR[o], c + DC[o]
                        if 0 <= nr < h and 0 <= nc < w and not grid[nr, nc]:
                            r, c = nr, nc
                            occ[r, c] += mc
                elif a == "R":
                    o = (o + max(1, n // mc)) % 4
                    occ[r, c] += n
                elif a == "C":
                    o = (o - max(1, n // mc)) % 4
                    occ[r, c] += n
                else:  # W or unknown -> dwell
                    occ[r, c] += n
    return occ, d.get("teamSize"), d.get("numTaskFinished")


def render_heatmap(name, grid, occ, team, finished):
    masked = np.ma.masked_where(grid, np.log1p(occ))
    h, w = grid.shape
    fig_w = min(16, max(5, w / 90))
    fig_h = min(16, max(4, h / 90))
    fig, ax = plt.subplots(figsize=(fig_w, fig_h), dpi=130)
    cmap = plt.get_cmap("inferno").copy()
    cmap.set_bad(color="#1a1a22")
    im = ax.imshow(masked, cmap=cmap, interpolation="nearest", aspect="equal")
    ax.set_title(f"{name}: agent-tick occupancy (log)  team={team} finished={finished}", fontsize=10)
    ax.set_xticks([]); ax.set_yticks([])
    fig.colorbar(im, ax=ax, shrink=0.7, label="log(1+agent-ticks)")
    path = OUT / f"heatmap_{name}.png"
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)
    nz = occ[occ > 0]
    pct = np.percentile(nz, [50, 90, 99]) if nz.size else [0, 0, 0]
    print(f"  heatmap_{name}.png  occupied={int((occ>0).sum())} cells  p50/p90/p99={pct[0]:.0f}/{pct[1]:.0f}/{pct[2]:.0f}")


def main():
    grids = {}
    print("MAPS:")
    for name, rel in MAPS.items():
        if not (ROOT / rel).exists():
            print(f"  (missing) {rel}")
            continue
        grids[name] = load_map(rel)
        render_map(name, grids[name])
    print("HEATMAPS:")
    for name, jrel in {"maze": "_viewdata/maze.json", "orz900d": "_viewdata/orz.json"}.items():
        jp = ROOT / jrel
        if not jp.exists() or name not in grids:
            print(f"  (skip {name}: {jrel} missing)")
            continue
        occ, team, fin = occupancy_from_json(jp, grids[name])
        render_heatmap(name, grids[name], occ, team, fin)
    print(f"\nAssets in {OUT}")


if __name__ == "__main__":
    sys.exit(main())
