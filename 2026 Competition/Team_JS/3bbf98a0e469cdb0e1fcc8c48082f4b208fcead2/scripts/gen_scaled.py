#!/usr/bin/env python3
# =============================================================================
# gen_scaled.py  --  generate scaled LoRR instances from a base example
# =============================================================================
# Rebuilds an instance on the SAME map with a chosen agent count so the local
# benchmark runs in the official congestion regime (the tiny example instances
# mislead). teamSize -> N, a fresh start-location set, delayConfig.seed -> seed.
# The map and task file are unchanged (the task pool wraps cyclically in the
# simulator, so the same .tasks drives any agent count).
#
# IMPORTANT: agent starts are sampled ONLY from the connected component reachable
# from the example's own agents. Some maps (Boston city, iron-harvest) contain
# disconnected free cells; placing an agent there makes the default planner's
# A* fail ("no path found") and crash. Restricting to the navigable component
# the example already uses avoids that.
#
# Usage:
#   python3 scripts/gen_scaled.py --base <example.json> --agents N --seed S \
#       --out-dir <dir>
# =============================================================================

from __future__ import annotations
import argparse, json, os, random
from collections import deque
from pathlib import Path

OBSTACLE = set("@T")  # everything else (., E, S, ...) is traversable (Grid.cpp)


def parse_map(map_path: Path):
    lines = map_path.read_text().splitlines()
    h = w = None; body = None
    for i, ln in enumerate(lines):
        s = ln.strip()
        if s.startswith("height"): h = int(s.split()[1])
        elif s.startswith("width"): w = int(s.split()[1])
        elif s == "map": body = i + 1; break
    if h is None or w is None or body is None:
        raise ValueError(f"bad map header in {map_path}")
    rows = lines[body:body + h]
    free = set()
    for r in range(h):
        row = rows[r] if r < len(rows) else ""
        for c in range(w):
            ch = row[c] if c < len(row) else "."
            if ch not in OBSTACLE:
                free.add(r * w + c)
    return h, w, free


def read_starts(agent_path: Path):
    out = []
    for ln in agent_path.read_text().splitlines():
        ln = ln.strip()
        if not ln or ln.startswith("#"):
            continue
        try:
            out.append(int(ln))
        except ValueError:
            continue
    # first numeric line is the agent count; drop it
    return out[1:] if out else out


def reachable_component(seeds, w, h, free):
    """4-connected flood (no column wraparound) over free cells from any seed."""
    seen = set()
    dq = deque()
    for s in seeds:
        if s in free and s not in seen:
            seen.add(s); dq.append(s)
    while dq:
        c = dq.popleft()
        r, col = divmod(c, w)
        nbrs = []
        if col + 1 < w: nbrs.append(c + 1)
        if col - 1 >= 0: nbrs.append(c - 1)
        if r + 1 < h: nbrs.append(c + w)
        if r - 1 >= 0: nbrs.append(c - w)
        for nc in nbrs:
            if nc in free and nc not in seen:
                seen.add(nc); dq.append(nc)
    return seen


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", type=Path, required=True)
    ap.add_argument("--agents", type=int, required=True)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out-dir", type=Path, required=True)
    args = ap.parse_args()

    base = args.base.resolve(); base_dir = base.parent
    cfg = json.loads(base.read_text())
    map_path = (base_dir / cfg["mapFile"]).resolve()
    task_path = (base_dir / cfg["taskFile"]).resolve()
    h, w, free = parse_map(map_path)

    ex_starts = read_starts((base_dir / cfg["agentFile"]).resolve())
    seeds = [s for s in ex_starts if s in free] or [next(iter(free))]
    pool = sorted(reachable_component(seeds, w, h, free))
    if args.agents > len(pool):
        raise SystemExit(f"reachable component has {len(pool)} cells < {args.agents} agents")

    rng = random.Random(args.seed * 1_000_003 + 17)
    starts = rng.sample(pool, args.agents)

    out = args.out_dir.resolve(); out.mkdir(parents=True, exist_ok=True)
    name = f"{base.stem}_a{args.agents}_s{args.seed}"
    agents_file = out / f"{name}.agents"
    with agents_file.open("w") as fh:
        fh.write("# scaled instance for LoRR 2026 calibration\n")
        fh.write(f"{args.agents}\n")
        for loc in starts:
            fh.write(f"{loc}\n")

    new_cfg = dict(cfg)
    new_cfg["mapFile"] = os.path.relpath(map_path, out)
    new_cfg["taskFile"] = os.path.relpath(task_path, out)
    new_cfg["agentFile"] = agents_file.name
    new_cfg["teamSize"] = args.agents
    dc = dict(cfg.get("delayConfig", {})); dc["seed"] = args.seed
    new_cfg["delayConfig"] = dc
    json_file = out / f"{name}.json"
    json_file.write_text(json.dumps(new_cfg, indent=2) + "\n")

    print(json.dumps({"json": str(json_file), "map": f"{h}x{w}",
                      "free_cells": len(free), "reachable": len(pool),
                      "agents": args.agents, "seed": args.seed}))


if __name__ == "__main__":
    main()
