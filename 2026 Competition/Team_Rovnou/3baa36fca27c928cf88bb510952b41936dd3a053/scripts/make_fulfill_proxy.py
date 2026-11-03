#!/usr/bin/env python3
"""Make fulfill DENSE-REGIME proxies: the official 2500 starts PLUS extra agents
on free walkable cells (deterministic), same map + tasks + delay config.

WHY: fulfill-B is 37% of our absolute gap vs #1 and its prod instance is denser
than the 2500-agent example (the FW-cap −32% regression was invisible at 2500).
Box card P5 asks whether fulfill at density shares iron's guide-supply-ceiling
signature (guide_paths_required >> processed). Unlike make_iron_proxy.py (a
prefix SHRINK of a 10k instance), fulfill needs a GROW: we keep all 2500
official starts and add N-2500 synthetic ones on unoccupied walkable cells
(seeded xorshift, deduped) so the official distribution is preserved as a core.

CAVEAT (stamped here per the plan): the synthetic start distribution != the
official fulfill-B instance. Use for MECHANISM classification (supply-ceiling
vs congestion signatures) only — never task-level conclusions.

t-wada TDD: run `--self-test` first; generation mirrors the loader format
(comment + count line + one cell id per line).

  scripts/make_fulfill_proxy.py --src example_problems/warehouse.domain/fulfill-example_2500.json --n 5000
  scripts/make_fulfill_proxy.py --self-test
"""
import argparse
import json
import os
import sys
import tempfile


def parse_agents(path):
    """Return cells. Format: optional '#' comments, a count line, count cells."""
    cells = []
    count = None
    with open(path) as f:
        for line in f:
            s = line.strip()
            if s == "" or s.startswith("#"):
                continue
            if count is None:
                count = int(s)
                continue
            cells.append(int(s))
    if count is None or len(cells) != count:
        raise ValueError(f"{path}: bad agents file (count={count}, got {len(cells)})")
    return cells


def parse_map_walkable(path):
    """Return (walkable_cell_ids, rows, cols) from an octile .map file."""
    rows = cols = None
    walkable = []
    with open(path) as f:
        lines = f.read().splitlines()
    grid_at = None
    for i, ln in enumerate(lines):
        if ln.startswith("height"):
            rows = int(ln.split()[1])
        elif ln.startswith("width"):
            cols = int(ln.split()[1])
        elif ln.strip() == "map":
            grid_at = i + 1
            break
    if rows is None or cols is None or grid_at is None:
        raise ValueError(f"{path}: not an octile map")
    for r in range(rows):
        row = lines[grid_at + r]
        for c in range(cols):
            if row[c] == ".":
                walkable.append(r * cols + c)
    return walkable, rows, cols


def xorshift64(seed):
    s = seed or 0x9E3779B97F4A7C15
    while True:
        s ^= (s << 13) & 0xFFFFFFFFFFFFFFFF
        s ^= s >> 7
        s ^= (s << 17) & 0xFFFFFFFFFFFFFFFF
        yield s


def grow_agents(base_cells, walkable, n, seed=12345):
    """base_cells + (n-len) unoccupied walkable cells, deterministic order."""
    if n < len(base_cells):
        raise ValueError(f"n={n} smaller than base {len(base_cells)} (use make_iron_proxy for shrink)")
    occupied = set(base_cells)
    free = [c for c in walkable if c not in occupied]
    if n - len(base_cells) > len(free):
        raise ValueError(f"map has only {len(free)} free walkable cells; cannot grow to {n}")
    rng = xorshift64(seed)
    out = list(base_cells)
    # Fisher-Yates prefix over the free list, seeded => deterministic placement.
    free = list(free)
    need = n - len(base_cells)
    for i in range(need):
        j = i + next(rng) % (len(free) - i)
        free[i], free[j] = free[j], free[i]
        out.append(free[i])
    return out


def write_agents(path, cells):
    with open(path, "w") as f:
        f.write("# version for LoRR 2026 (synthetic dense proxy — see make_fulfill_proxy.py)\n")
        f.write(f"{len(cells)}\n")
        for c in cells:
            f.write(f"{c}\n")


def make_proxy(src_json, n, name_prefix="fulfill-proxy"):
    base = os.path.dirname(src_json)
    d = json.load(open(src_json))
    base_cells = parse_agents(os.path.join(base, d["agentFile"]))
    walkable, _, _ = parse_map_walkable(os.path.join(base, d["mapFile"]))
    cells = grow_agents(base_cells, walkable, n)
    rel_agents = os.path.join("agents", f"{name_prefix}_{n}.agents")
    write_agents(os.path.join(base, rel_agents), cells)
    d2 = dict(d)
    d2["teamSize"] = n
    d2["agentFile"] = rel_agents
    json_path = os.path.join(base, f"{name_prefix}_{n}.json")
    with open(json_path, "w") as f:
        json.dump(d2, f, indent=2)
    return json_path, len(cells)


def self_test():
    tmp = tempfile.mkdtemp()
    os.makedirs(os.path.join(tmp, "agents"))
    os.makedirs(os.path.join(tmp, "maps"))
    # 2x4 map, 6 walkable (row0 all, row1 cols 0-1), 2 obstacles.
    with open(os.path.join(tmp, "maps", "m.map"), "w") as f:
        f.write("type octile\nheight 2\nwidth 4\nmap\n....\n..@@\n")
    with open(os.path.join(tmp, "agents", "src.agents"), "w") as f:
        f.write("# version for LoRR 2026\n2\n0\n5\n")
    src_json = os.path.join(tmp, "src.json")
    json.dump({"mapFile": "maps/m.map", "agentFile": "agents/src.agents",
               "teamSize": 2, "taskFile": "tasks/t.tasks", "agentCounter": 3,
               "agentSize": 1.0, "numTasksReveal": 1.5,
               "delayConfig": {"seed": 0}}, open(src_json, "w"))

    walkable, r, c = parse_map_walkable(os.path.join(tmp, "maps", "m.map"))
    assert (r, c) == (2, 4) and walkable == [0, 1, 2, 3, 4, 5], (r, c, walkable)

    jp, n = make_proxy(src_json, 5, name_prefix="p")
    assert n == 5
    d = json.load(open(jp))
    assert d["teamSize"] == 5 and d["taskFile"] == "tasks/t.tasks"
    got = parse_agents(os.path.join(tmp, d["agentFile"]))
    assert got[:2] == [0, 5], got            # official starts preserved, in order
    assert len(set(got)) == 5, got           # dedupe
    assert all(g in walkable for g in got), got
    # determinism: regenerate => identical.
    jp2, _ = make_proxy(src_json, 5, name_prefix="p2")
    got2 = parse_agents(os.path.join(tmp, json.load(open(jp2))["agentFile"]))
    assert got2 == got, (got, got2)
    # over-grow rejected (only 4 free cells beyond the 2 starts).
    try:
        make_proxy(src_json, 8, name_prefix="p3")
        raise AssertionError("expected ValueError for n beyond free cells")
    except ValueError:
        pass
    print("self-test OK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src")
    ap.add_argument("--n", type=int)
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()
    if args.self_test:
        self_test()
        return
    if not args.src or not args.n:
        ap.error("--src and --n required (or --self-test)")
    jp, n = make_proxy(args.src, args.n)
    print(f"wrote {jp} ({n} agents)")


if __name__ == "__main__":
    main()
