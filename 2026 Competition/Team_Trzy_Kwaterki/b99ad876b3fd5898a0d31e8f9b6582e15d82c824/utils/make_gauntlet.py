#!/usr/bin/env python3
"""Gauntlet instance generator (DESIGN_v7 Tier 1).

Crops the narrows band of orz900d (rows 0-360, cols 640-960 — where the
real-config jam lives) into a standalone map, then synthesizes cross-traffic
tasks: every task's errands alternate between the left and right thirds of
the crop, so all traffic crosses the narrow connectors. Densities are chosen
to bracket the jam point; the baseline (no lanes) MUST reproduce the jam —
the repro is the instrument.

Outputs under example_problems/game.domain/:
  maps/gauntlet_orz.map, agents/gauntlet_orz_<N>.agents,
  tasks/gauntlet_orz_8000.tasks, gauntlet_orz_<N>.json
"""
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

ROOT = Path(__file__).resolve().parent.parent / "example_problems/game.domain"
R0, R1, C0, C1 = 0, 360, 640, 960
DENSITIES = [300, 600, 900]
NTASKS = 8000
SEED = 42


def main():
    with open(ROOT / "maps/orz900d.map") as f:
        lines = f.read().splitlines()
    H = int(lines[1].split()[1])
    W = int(lines[2].split()[1])
    full = np.array([[c in ".G" for c in row] for row in lines[4:4 + H]],
                    dtype=bool)
    crop = full[R0:R1, C0:C1].copy()
    h, w = crop.shape
    crop[0, :] = crop[-1, :] = crop[:, 0] = crop[:, -1] = False  # seal border

    lbl, n = ndimage.label(crop, structure=np.array([[0, 1, 0], [1, 1, 1],
                                                     [0, 1, 0]]))
    sizes = np.bincount(lbl.ravel())[1:]
    crop = lbl == (np.argmax(sizes) + 1)
    print(f"gauntlet {h}x{w}: {crop.sum():,} free cells "
          f"(dropped {n - 1} minor components)")

    # endpoint bands flanking the narrows (middle third): close enough that
    # a round trip is a few hundred ticks at counter=3 — throughput signal,
    # not trip-length signal (v1 used the outer thirds: mean service ~2000
    # ticks = one task per run, no dynamic range)
    lo, hi = w // 3, 2 * w // 3
    left = np.argwhere(crop[:, max(0, lo - 30):lo]) + [0, max(0, lo - 30)]
    right = np.argwhere(crop[:, hi:hi + 30]) + [0, hi]
    print(f"left band: {len(left)} cells, right band: {len(right)} cells")
    assert len(left) > 400 and len(right) > 400, "band too small"

    (ROOT / "maps").mkdir(exist_ok=True)
    with open(ROOT / "maps/gauntlet_orz.map", "w") as f:
        f.write(f"type octile\nheight {h}\nwidth {w}\nmap\n")
        for r in range(h):
            f.write("".join("." if crop[r, c] else "@" for c in range(w)) + "\n")

    rng = np.random.default_rng(SEED)
    free = np.argwhere(crop)
    for N in DENSITIES:
        starts = free[rng.choice(len(free), N, replace=False)]
        with open(ROOT / f"agents/gauntlet_orz_{N}.agents", "w") as f:
            f.write(f"# version for LoRR 2026\n{N}\n")
            for r, c in starts:
                f.write(f"{r * w + c}\n")

    with open(ROOT / f"tasks/gauntlet_orz_{NTASKS}.tasks", "w") as f:
        f.write(f"# version for LoRR 2026\n{NTASKS}\n")
        for i in range(NTASKS):
            a = left[rng.integers(len(left))]
            b = right[rng.integers(len(right))]
            if i % 2:
                a, b = b, a
            f.write(f"{a[0] * w + a[1]},{b[0] * w + b[1]}\n")

    base = json.load(open(ROOT / "orz-real_4000.json"))
    for N in DENSITIES:
        prob = dict(base)
        prob["mapFile"] = "maps/gauntlet_orz.map"
        prob["agentFile"] = f"agents/gauntlet_orz_{N}.agents"
        prob["taskFile"] = f"tasks/gauntlet_orz_{NTASKS}.tasks"
        prob["teamSize"] = N
        with open(ROOT / f"gauntlet_orz_{N}.json", "w") as f:
            json.dump(prob, f, indent=2)
    print(f"wrote map + {len(DENSITIES)} agent files + tasks + problem jsons")
    print(f"density at N=900: {900 / crop.sum() * 100:.1f}% "
          f"(orz real 4000a = {4000 / 96603 * 100:.1f}%)")


if __name__ == "__main__":
    main()
