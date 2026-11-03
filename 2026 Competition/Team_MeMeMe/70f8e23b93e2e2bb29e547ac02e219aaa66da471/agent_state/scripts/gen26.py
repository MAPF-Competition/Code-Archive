#!/usr/bin/env python3
"""Generate a local mock of the LoRR 2026 evaluation benchmark.

The official evaluation (leagueofrobotrunners.org/evaluation) uses 12 hidden
instances across the 7 PUBLIC maps shipped in Start-Kit/example_problems,
with parameters drawn from published ranges:

  team size 50-10,000 | max counter 3-10 | delay magnitude 1-200 [low,high]
  delay duration: uniform|gaussian | delay probability 0.0005-0.02
  delay events: bernoulli|poisson | simulation 3,000-60,000 ticks
  min communication time 250-5,000 ms | errands/task 2-5
  task distribution: random | distance-based

This script samples those ranges (seeded, reproducible) and writes a
self-contained 12-instance suite to bench/mock26/:

  bench/mock26/<NAME>.json      instance (2026 format)
  bench/mock26/maps|agents|tasks/...
  bench/mock26/suite.json       {name: {steps, commMs}} for bench/run.py

All parameters are sampled UNIFORMLY from the official ranges; team size is
clamped to map capacity (density <= 1/3 of free cells — you cannot put 10,000
agents in a 32x32 maze). Pass --short for tractable local sim lengths (1k-3k).

Usage:
  python3 bench/gen26.py                 # 12 instances, seed 0, official lengths
  python3 bench/gen26.py --seed 7        # a different draw
  python3 bench/gen26.py --per-map 6     # 42 instances
  python3 bench/gen26.py --short         # short local sim lengths
"""
import argparse
import json
import random
import shutil
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
EXAMPLES = REPO / "Start-Kit" / "example_problems"
OUT = REPO / "bench" / "mock26"

# (instance name prefix, domain dir, map file, #instances, team-size range)
# Mirrors the official page: small pathological / large industrial / XL challenge.
PLAN = [
    ("MAZE",      "maze.domain",         "maze-32-32-2.map",                  1, (50, 400)),
    ("ROOM",      "room.domain",         "room-64-64-16.map",                 1, (100, 1000)),
    ("RANDOM",    "random.domain",       "random-64-64-10.map",               2, (100, 1500)),
    ("CITY",      "city.domain",         "Boston_0_256.map",                  2, (1000, 6000)),
    ("WAREHOUSE", "warehouse.domain",    "warehouse_long_corridor_large.map", 2, (2000, 8000)),
    ("GAME",      "game.domain",         "orz900d.map",                       2, (2000, 10000)),
    ("IRON",      "iron_harvest.domain", "scene_mp_2p_01.map",                2, (2000, 10000)),
]


def load_free_cells(map_path: Path):
    """Free cells restricted to the LARGEST connected component — maps like
    Boston/iron_harvest contain disconnected pockets, and agents/tasks split
    across components make pathfinding impossible (planner aborts)."""
    lines = map_path.read_text().splitlines()
    height = int(lines[1].split()[1])
    width = int(lines[2].split()[1])
    grid = lines[4:4 + height]
    free = {r * width + c
            for r, row in enumerate(grid)
            for c, ch in enumerate(row[:width]) if ch == "."}
    best = []
    seen = set()
    for start in free:
        if start in seen:
            continue
        comp, stack = [], [start]
        seen.add(start)
        while stack:
            v = stack.pop()
            comp.append(v)
            r, c = divmod(v, width)
            for nb, ok in ((v - width, r > 0), (v + width, r < height - 1),
                           (v - 1, c > 0), (v + 1, c < width - 1)):
                if ok and nb in free and nb not in seen:
                    seen.add(nb)
                    stack.append(nb)
        if len(comp) > len(best):
            best = comp
    return sorted(best), width


def sample_tasks(rng, free, free_set, width, n_tasks, errands_rng, dist_mode):
    """Task = sequence of errand locations. 'distance' mode keeps consecutive
    errands within a Manhattan band (local proxy for the official
    distance-based sampler, whose exact definition is not published).
    Distance candidates are drawn as offsets + O(1) set membership so huge
    maps (iron_harvest: 2.2M free cells) stay fast."""
    tasks = []
    band = max(8, width // 5)
    for _ in range(n_tasks):
        k = rng.randint(*errands_rng)
        errands = [rng.choice(free)]
        while len(errands) < k:
            if dist_mode == "distance":
                prev = errands[-1]
                for _try in range(20):
                    dx = rng.randint(-band, band)
                    dy = rng.randint(-(band - abs(dx)), band - abs(dx))
                    cand = prev + dy * width + dx
                    if cand in free_set and cand != prev:
                        break
                else:
                    cand = rng.choice(free)  # fallback: keep progress guaranteed
            else:
                cand = rng.choice(free)
            errands.append(cand)
        tasks.append(errands)
    return tasks


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--short", action="store_true",
                    help="short local sim lengths (1k-3k) instead of official 3k-60k")
    ap.add_argument("--per-map", type=int, default=None,
                    help="generate N instances per map (default: official-like 12 total)")
    ap.add_argument("--max-tasks", type=int, default=50000,
                    help="cap tasks per instance (bounds disk; 50k ~= 2MB/file). "
                         "Raise for full official-length uncapped runs.")
    args = ap.parse_args()
    rng = random.Random(args.seed)

    # wipe previous generation so no stale instances survive a re-run
    if OUT.exists():
        shutil.rmtree(OUT)
    for sub in ("maps", "agents", "tasks"):
        (OUT / sub).mkdir(parents=True, exist_ok=True)

    suite = {}
    total = 0
    for prefix, domain, map_name, count, team_rng in PLAN:
        if args.per_map:
            count = args.per_map
        src_map = EXAMPLES / domain / "maps" / map_name
        shutil.copy2(src_map, OUT / "maps" / map_name)
        free, width = load_free_cells(src_map)
        free_set = set(free)
        cap = len(free) // 3  # keep density sane on small maps
        pad = max(2, len(str(count)))
        for i in range(1, count + 1):
            name = f"{prefix}-{i:0{pad}d}" if count > 1 else prefix
            # official ranges (leagueofrobotrunners.org/evaluation), sampled
            # uniformly; team size clamped to map capacity (density <= 1/3)
            team = rng.randint(50, min(10000, cap))
            agents = rng.sample(free, team)
            counter = rng.randint(3, 10)
            lo = rng.randint(1, 199)
            hi = rng.randint(lo + 1, 200)
            pdelay = round(rng.uniform(0.0005, 0.02), 5)
            event = rng.choice(["poisson", "bernoulli"])
            duration = rng.choice(["uniform", "gaussian"])
            dist_mode = rng.choice(["random", "distance"])
            steps = rng.randint(1000, 3000) if args.short else rng.randint(3000, 60000)
            comm_ms = rng.randint(250, 5000)

            n_tasks = min(max(1000, team * 10), args.max_tasks)
            tasks = sample_tasks(rng, free, free_set, width, n_tasks, (2, 5), dist_mode)

            afile, tfile = f"agents/{name}.agents", f"tasks/{name}.tasks"
            (OUT / afile).write_text(
                "# version for LoRR 2026\n" + f"{team}\n" + "\n".join(map(str, agents)) + "\n")
            (OUT / tfile).write_text(
                "# version for LoRR 2026\n" + f"{len(tasks)}\n"
                + "\n".join(",".join(map(str, t)) for t in tasks) + "\n")

            inst = {
                "mapFile": f"maps/{map_name}",
                "agentFile": afile,
                "teamSize": team,
                "taskFile": tfile,
                "numTasksReveal": 1.5,
                "version": "2026 LoRR",
                "agentCounter": counter,
                "agentSize": 1.0,
                "delayConfig": {
                    "seed": rng.randint(0, 2**31 - 1),
                    "minDelay": lo, "maxDelay": hi,
                    "eventModel": event, "pDelay": pdelay,
                    "durationModel": duration,
                    "gaussMeanRatio": 0.5, "gaussStdRatio": 0.22,
                },
            }
            (OUT / f"{name}.json").write_text(json.dumps(inst, indent=4) + "\n")
            suite[name] = {"steps": steps, "commMs": comm_ms}
            total += 1
            print(f"  {name:12s} team={team:5d} counter={counter} delay=[{lo},{hi}] "
                  f"p={pdelay} {event}/{duration} tasks={len(tasks)} dist={dist_mode} "
                  f"steps={steps} comm={comm_ms}ms")

    (OUT / "suite.json").write_text(json.dumps(suite, indent=4) + "\n")
    print(f"\nwrote {total} instances to {OUT.relative_to(REPO)} (seed={args.seed})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
