#!/usr/bin/env python3
"""Generate a deterministic LoRR proxy instance (map + agents + tasks + json).

Purpose: measure flow benefit on OPEN maps at controlled (size, density) WITHOUT
the field-timeout confound -- separate the timeout boundary from the benefit
boundary (see the large-open flow investigation). Offline test tooling; the
seeded RNG is fine here (it never runs in the solver).

    python3 scripts/gen_proxy_instance.py --name openA --rows 96 --cols 96 \
        --obstacle-pct 10 --agents 1400 --tasks 12000 --seed 1
"""
import argparse
import os
import random

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DOMAIN = os.path.join(ROOT, "example_problems", "proxy.domain")


def largest_component(walk, rows, cols):
    """BFS the largest 4-connected walkable component; return a set of cells."""
    seen = [False] * (rows * cols)
    best = []
    for s in range(rows * cols):
        if not walk[s] or seen[s]:
            continue
        comp = []
        stack = [s]
        seen[s] = True
        while stack:
            u = stack.pop()
            comp.append(u)
            r, c = divmod(u, cols)
            for nr, nc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if 0 <= nr < rows and 0 <= nc < cols:
                    v = nr * cols + nc
                    if walk[v] and not seen[v]:
                        seen[v] = True
                        stack.append(v)
        if len(comp) > len(best):
            best = comp
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", required=True)
    ap.add_argument("--rows", type=int, default=96)
    ap.add_argument("--cols", type=int, default=96)
    ap.add_argument("--obstacle-pct", type=float, default=10.0)
    ap.add_argument("--agents", type=int, default=1400)
    ap.add_argument("--tasks", type=int, default=12000)
    ap.add_argument("--errands", type=int, default=2)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--reveal", type=float, default=1.5)
    a = ap.parse_args()

    rng = random.Random(a.seed)
    rows, cols = a.rows, a.cols
    n = rows * cols
    walk = [True] * n
    for i in range(n):
        if rng.random() < a.obstacle_pct / 100.0:
            walk[i] = False

    comp = largest_component(walk, rows, cols)
    # keep only the largest component walkable (guarantees connectivity)
    inbig = [False] * n
    for c in comp:
        inbig[c] = True
    for i in range(n):
        if walk[i] and not inbig[i]:
            walk[i] = False
    free = comp
    if len(free) < a.agents + 4:
        raise SystemExit("map too small/dense for %d agents" % a.agents)

    os.makedirs(os.path.join(DOMAIN, "maps"), exist_ok=True)
    os.makedirs(os.path.join(DOMAIN, "agents"), exist_ok=True)
    os.makedirs(os.path.join(DOMAIN, "tasks"), exist_ok=True)

    # map (movingai)
    map_rel = "maps/%s.map" % a.name
    with open(os.path.join(DOMAIN, map_rel), "w") as f:
        f.write("type octile\nheight %d\nwidth %d\nmap\n" % (rows, cols))
        for r in range(rows):
            f.write("".join("." if walk[r * cols + c] else "@"
                            for c in range(cols)) + "\n")

    # agents: distinct start cells from the free set
    starts = rng.sample(free, a.agents)
    ag_rel = "agents/%s.agents" % a.name
    with open(os.path.join(DOMAIN, ag_rel), "w") as f:
        f.write("# version for LoRR 2026\n%d\n" % a.agents)
        f.write("\n".join(str(s) for s in starts) + "\n")

    # tasks: each an errand chain of distinct free cells
    tk_rel = "tasks/%s.tasks" % a.name
    with open(os.path.join(DOMAIN, tk_rel), "w") as f:
        f.write("# version for LoRR 2026\n%d\n" % a.tasks)
        for _ in range(a.tasks):
            chain = rng.sample(free, a.errands)
            f.write(",".join(str(c) for c in chain) + "\n")

    # json instance
    js = os.path.join(DOMAIN, "%s.json" % a.name)
    with open(js, "w") as f:
        f.write(
            '{\n    "mapFile": "%s",\n    "agentFile": "%s",\n'
            '    "teamSize": %d,\n    "taskFile": "%s",\n'
            '    "numTasksReveal": %s,\n    "version": "2026 LoRR",\n'
            '    "agentCounter": 3,\n    "agentSize": 1.0,\n'
            '    "delayConfig": {"seed": 0, "minDelay": 1, "maxDelay": 4,\n'
            '        "eventModel": "bernoulli", "pDelay": 0.01,\n'
            '        "durationModel": "uniform", "gaussMeanRatio": 0.5,\n'
            '        "gaussStdRatio": 0.22}\n}\n'
            % (map_rel, ag_rel, a.agents, tk_rel, a.reveal)
        )

    density = 100.0 * a.agents / len(free)
    print("wrote %s  (%dx%d, free=%d, agents=%d, density=%.1f%%, tasks=%d)"
          % (js, rows, cols, len(free), a.agents, density, a.tasks))


if __name__ == "__main__":
    main()
