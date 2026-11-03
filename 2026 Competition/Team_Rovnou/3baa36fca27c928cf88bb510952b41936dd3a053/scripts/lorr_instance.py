#!/usr/bin/env python3
"""Read and write LoRR instances: map, agents, tasks, config.

Extracted because `make_fulfill_proxy.py` and `make_rand_proxy.py` each carry
their own copy of `parse_agents` / `parse_map_walkable`, and a third copy was
about to be written for the bootstrap fixture. The loader-side format is fixed
by `src/driver.cpp` (`read_int_vec`, `read_param_json`) and by `src/Grid.cpp`:

  agents file  optional '#' comments, a count line, then `count` cell ids
  tasks file   same shape, but each row is a comma-separated ERRAND CHAIN
  map file     movingai octile; Grid.cpp loads '@'/'T' as 1 (wall), else 0

Offline tooling only. The seeded RNG here never runs in the solver.

    python3 scripts/lorr_instance.py --self-test
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import tempfile
from collections import deque
from dataclasses import dataclass, replace as _replace


# --------------------------------------------------------------------------- #
# File format
# --------------------------------------------------------------------------- #
_HEADER = "# version for LoRR 2026"


def _parse_count_file(path):
    """Returns the payload rows of a `# comment / count / rows` file.

    Raises:
        ValueError: when the count line disagrees with the number of rows. A
            silently-wrong count is how a fixture ships half its tasks.
    """
    rows, count = [], None
    with open(path) as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            if count is None:
                count = int(s)
                continue
            rows.append(s)
    if count is None or len(rows) != count:
        raise ValueError(
            f"{path}: count line says {count}, file has {len(rows)} rows")
    return rows


def parse_agents(path):
    """Returns the start cell of each robot, in robot-id order."""
    return [int(r) for r in _parse_count_file(path)]


def parse_tasks(path):
    """Returns one errand chain per task, as a tuple of cell ids."""
    return [tuple(int(x) for x in r.split(",")) for r in _parse_count_file(path)]


def _header(notes):
    """`inc/common.h::read_int_vec` skips any line starting with '#', before the
    count line and between rows. Provenance rides there, where the loader cannot
    see it and a human cannot miss it."""
    out = [_HEADER]
    out.extend(f"# {n}" for n in (notes or ()))
    return "\n".join(out) + "\n"


def write_agents(path, cells, notes=()):
    with open(path, "w") as f:
        f.write(_header(notes))
        f.write(f"{len(cells)}\n")
        f.writelines(f"{c}\n" for c in cells)


def write_tasks(path, chains, notes=()):
    with open(path, "w") as f:
        f.write(_header(notes))
        f.write(f"{len(chains)}\n")
        f.writelines(",".join(str(c) for c in chain) + "\n" for chain in chains)


def parse_map_walkable(path):
    """Returns (walkable_cell_ids: set[int], rows, cols).

    Mirrors src/Grid.cpp: any cell that is not '@' or 'T' is free. Getting this
    backwards would silently place robots inside walls.
    """
    rows = cols = None
    body_at = None
    lines = open(path).read().splitlines()
    for i, ln in enumerate(lines):
        if ln.startswith("height"):
            rows = int(ln.split()[1])
        elif ln.startswith("width"):
            cols = int(ln.split()[1])
        elif ln.strip() == "map":
            body_at = i + 1
            break
    if rows is None or cols is None or body_at is None:
        raise ValueError(f"{path}: not a movingai octile map")
    walkable = set()
    for r in range(rows):
        line = lines[body_at + r]
        for c in range(cols):
            if c < len(line) and line[c] not in ("@", "T"):
                walkable.add(r * cols + c)
    return walkable, rows, cols


def component_of(walkable, rows, cols, seed_cell):
    """The 4-connected free component containing `seed_cell`."""
    if seed_cell not in walkable:
        raise ValueError(f"seed cell {seed_cell} is not walkable")
    seen = {seed_cell}
    q = deque([seed_cell])
    while q:
        u = q.popleft()
        r, c = divmod(u, cols)
        for nr, nc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if 0 <= nr < rows and 0 <= nc < cols:
                v = nr * cols + nc
                if v in walkable and v not in seen:
                    seen.add(v)
                    q.append(v)
    return seen


# --------------------------------------------------------------------------- #
# Deterministic RNG. Never used inside the solver; seeded and reproducible.
# --------------------------------------------------------------------------- #
class SplitMix64:
    """The same generator rovnou uses, so a fixture's provenance is checkable."""

    def __init__(self, seed):
        self.state = seed & 0xFFFFFFFFFFFFFFFF

    def next(self):
        self.state = (self.state + 0x9E3779B97F4A7C15) & 0xFFFFFFFFFFFFFFFF
        z = self.state
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & 0xFFFFFFFFFFFFFFFF
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & 0xFFFFFFFFFFFFFFFF
        return z ^ (z >> 31)

    def below(self, n):
        """Uniform on [0, n) by rejection: a plain modulo would bias the tail."""
        if n <= 0:
            raise ValueError("n must be positive")
        limit = (1 << 64) - ((1 << 64) % n)
        while True:
            x = self.next()
            if x < limit:
                return x % n


# --------------------------------------------------------------------------- #
# Instance
# --------------------------------------------------------------------------- #
@dataclass(frozen=True)
class Instance:
    name: str
    json_path: str
    map_path: str
    starts: tuple
    tasks: tuple
    team_size: int
    agent_counter: int
    agent_size: float
    num_tasks_reveal: float
    delay_config: str          # json-encoded, so the dataclass stays hashable
    walkable: frozenset
    rows: int
    cols: int

    def replace(self, **kw):
        for k in ("starts", "tasks"):
            if k in kw:
                kw[k] = tuple(kw[k])
        return _replace(self, **kw)


def load_instance(json_path):
    base = os.path.dirname(os.path.abspath(json_path))
    cfg = json.load(open(json_path))
    map_path = os.path.join(base, cfg["mapFile"])
    walkable, rows, cols = parse_map_walkable(map_path)
    return Instance(
        name=os.path.splitext(os.path.basename(json_path))[0],
        json_path=os.path.abspath(json_path),
        map_path=map_path,
        starts=tuple(parse_agents(os.path.join(base, cfg["agentFile"]))),
        tasks=tuple(parse_tasks(os.path.join(base, cfg["taskFile"]))),
        team_size=int(cfg["teamSize"]),
        agent_counter=int(cfg.get("agentCounter", 10)),
        agent_size=float(cfg.get("agentSize", 1.0)),
        num_tasks_reveal=float(cfg.get("numTasksReveal", 1)),
        delay_config=json.dumps(cfg.get("delayConfig", {}), sort_keys=True),
        walkable=frozenset(walkable),
        rows=rows,
        cols=cols,
    )


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


# --------------------------------------------------------------------------- #
def _self_test():
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "x.agents")
        write_agents(p, [3, 1, 2])
        assert parse_agents(p) == [3, 1, 2]
        t = os.path.join(d, "x.tasks")
        write_tasks(t, [(1, 2), (3, 4)])
        assert parse_tasks(t) == [(1, 2), (3, 4)]
        with open(p, "w") as f:
            f.write("2\n1\n2\n3\n")
        try:
            parse_agents(p)
            raise AssertionError("a lying count line must raise")
        except ValueError:
            pass

        m = os.path.join(d, "x.map")
        open(m, "w").write("type octile\nheight 2\nwidth 3\nmap\n.@.\n...\n")
        walk, rows, cols = parse_map_walkable(m)
        assert (rows, cols) == (2, 3)
        assert walk == {0, 2, 3, 4, 5}
        # cell 0 is cut off from the rest by the wall at 1 and reaches via row 1.
        assert component_of(walk, rows, cols, 0) == {0, 3, 4, 5, 2}

    r = SplitMix64(42)
    assert SplitMix64(42).next() == r.next()
    draws = [SplitMix64(7).below(5) for _ in range(1)]
    assert all(0 <= x < 5 for x in draws)
    counts = [0] * 5
    g = SplitMix64(1)
    for _ in range(5000):
        counts[g.below(5)] += 1
    assert all(850 < c < 1150 for c in counts), counts
    print("lorr_instance self-test: ok")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--self-test", action="store_true")
    a = ap.parse_args()
    if a.self_test:
        _self_test()
    else:
        ap.print_help()
        sys.exit(2)
