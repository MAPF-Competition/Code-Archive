#!/usr/bin/env python3
"""Self-contained 2026 LoRR benchmark instance generator.

Generates maps, agents, tasks, and problem JSON files in the 2026 format
with delay configuration support.
"""

import os
import json
import random
import sys
from typing import List, Tuple, Dict, Optional


FREE_CHARS = {".", "G", "S", "E"}


def load_map(map_path: str):
    """Load a map file in MovingAI octile format.

    Returns (height, width, grid_bool, num_free)
    where grid_bool[r][c] is True if the cell is traversable.
    """
    with open(map_path, "r") as f:
        lines = [l.strip() for l in f if l.strip()]
    h = int(lines[1].split()[-1])
    w = int(lines[2].split()[-1])
    grid = []
    free = 0
    for line in lines[4:]:
        row = [c in FREE_CHARS for c in line]
        grid.append(row)
        free += sum(row)
    return h, w, grid, free


def find_largest_cc(h: int, w: int, grid: List[List[bool]]):
    """Keep only the largest connected component, mark others as blocked."""
    ccm = [[-1 for _ in range(w)] for _ in range(h)]
    ccm_cnt: Dict[int, int] = {}
    ccm_idx = 0

    for r in range(h):
        for c in range(w):
            if not grid[r][c]:
                ccm[r][c] = -2

    for r in range(h):
        for c in range(w):
            if ccm[r][c] == -1:
                open_list = [(r, c)]
                ccm_cnt[ccm_idx] = 0
                while open_list:
                    cr, cc = open_list.pop()
                    if ccm[cr][cc] > -1:
                        continue
                    ccm[cr][cc] = ccm_idx
                    ccm_cnt[ccm_idx] += 1
                    for nr, nc in [
                        (cr - 1, cc),
                        (cr + 1, cc),
                        (cr, cc - 1),
                        (cr, cc + 1),
                    ]:
                        if 0 <= nr < h and 0 <= nc < w and ccm[nr][nc] == -1:
                            open_list.append((nr, nc))
                ccm_idx += 1

    if len(ccm_cnt) <= 1:
        return

    largest_idx = max(ccm_cnt, key=ccm_cnt.get)
    for r in range(h):
        for c in range(w):
            if grid[r][c] and ccm[r][c] != largest_idx:
                grid[r][c] = False


def generate_agents(
    h: int, w: int, grid: List[List[bool]], n_agents: int, seed: int
) -> List[Tuple[int, int]]:
    """Generate unique start locations for agents on free cells."""
    rng = random.Random(seed)
    free_cells = [(r, c) for r in range(h) for c in range(w) if grid[r][c]]
    if n_agents > len(free_cells):
        raise ValueError(
            f"{n_agents} agents requested but only {len(free_cells)} free cells"
        )
    return rng.sample(free_cells, n_agents)


def generate_tasks(
    h: int,
    w: int,
    grid: List[List[bool]],
    n_tasks: int,
    min_errands: int,
    max_errands: int,
    seed: int,
) -> List[List[Tuple[int, int]]]:
    """Generate tasks, each with random errands on free cells."""
    rng = random.Random(seed)
    free_cells = [(r, c) for r in range(h) for c in range(w) if grid[r][c]]
    tasks = []
    for _ in range(n_tasks):
        n_errands = rng.randint(min_errands, max_errands)
        errands = rng.choices(free_cells, k=n_errands)
        tasks.append(errands)
    return tasks


def encode_loc(w: int, loc: Tuple[int, int]) -> int:
    return loc[0] * w + loc[1]


def get_default_delay_config() -> dict:
    return {
        "seed": 0,
        "minDelay": 1,
        "maxDelay": 4,
        "eventModel": "bernoulli",
        "pDelay": 0.01,
        "durationModel": "uniform",
        "gaussMeanRatio": 0.5,
        "gaussStdRatio": 0.22,
    }


def write_instance(
    out_dir: str,
    map_relpath: str,
    agents: List[Tuple[int, int]],
    task_count: int,
    tasks: List[List[Tuple[int, int]]],
    w: int,
    n_agents: int,
    reveal_num: float,
    agent_counter: int,
    agent_size: float,
    delay_config: dict,
    name: str,
):
    """Write all files for a single problem instance."""
    os.makedirs(os.path.join(out_dir, "agents"), exist_ok=True)
    os.makedirs(os.path.join(out_dir, "tasks"), exist_ok=True)

    agent_file = f"{name}.agents"
    task_file = f"{name}.tasks"
    problem_file = f"{name}.json"

    # Write agents
    with open(os.path.join(out_dir, "agents", agent_file), "w") as f:
        f.write("# version for LoRR 2026\n")
        f.write(f"{n_agents}\n")
        for loc in agents:
            f.write(f"{encode_loc(w, loc)}\n")

    # Write tasks
    with open(os.path.join(out_dir, "tasks", task_file), "w") as f:
        f.write("# version for LoRR 2026\n")
        f.write(f"{task_count}\n")
        for task in tasks:
            f.write(",".join(str(encode_loc(w, loc)) for loc in task) + "\n")

    # Write problem JSON
    problem = {
        "mapFile": map_relpath,
        "agentFile": f"agents/{agent_file}",
        "teamSize": n_agents,
        "taskFile": f"tasks/{task_file}",
        "numTasksReveal": reveal_num,
        "version": "2026 LoRR",
        "agentCounter": agent_counter,
        "agentSize": agent_size,
        "delayConfig": delay_config,
    }
    with open(os.path.join(out_dir, problem_file), "w") as f:
        json.dump(problem, f, indent=2)


def create_instance(
    out_dir: str,
    map_path: str,
    map_name: str,
    n_agents: int,
    n_tasks: int,
    reveal_num: float = 1.5,
    min_errands: int = 2,
    max_errands: int = 4,
    agent_counter: int = 3,
    agent_size: float = 1.0,
    delay_config: Optional[dict] = None,
    instance_name: Optional[str] = None,
    seed: int = 0,
):
    """Create a single problem instance."""
    if delay_config is None:
        delay_config = get_default_delay_config()

    h, w, grid, num_free = load_map(map_path)
    find_largest_cc(h, w, grid)
    num_free = sum(sum(r) for r in grid)

    if n_agents > num_free:
        raise ValueError(f"Requested {n_agents} agents but only {num_free} free cells")

    if instance_name is None:
        instance_name = f"{map_name}_{n_agents}agents"

    # Copy map to instance directory
    os.makedirs(os.path.join(out_dir, "maps"), exist_ok=True)
    map_dest = os.path.join(out_dir, "maps", os.path.basename(map_path))
    if not os.path.exists(map_dest):
        import shutil

        shutil.copy(map_path, map_dest)
    map_relpath = f"maps/{os.path.basename(map_path)}"

    agents = generate_agents(h, w, grid, n_agents, seed)
    tasks = generate_tasks(h, w, grid, n_tasks, min_errands, max_errands, seed + 1)

    write_instance(
        out_dir,
        map_relpath,
        agents,
        n_tasks,
        tasks,
        w,
        n_agents,
        reveal_num,
        agent_counter,
        agent_size,
        delay_config,
        instance_name,
    )

    num_free = sum(1 for row in grid for cell in row if cell)
    return num_free


def create_instance_set(out_dir: str, configs: List[dict], maps_dir: str):
    """Create multiple instances from a configuration list."""
    for i, cfg in enumerate(configs):
        map_filename = cfg["map_file"]
        map_path = os.path.join(maps_dir, map_filename)
        if not os.path.exists(map_path):
            print(f"  SKIP: map not found at {map_path}")
            continue

        map_name = os.path.splitext(map_filename)[0]
        n_agents = cfg["agents"]
        task_ratio = cfg.get("task_ratio", 8)  # default tasks = agents * ratio
        n_tasks = cfg.get("n_tasks", n_agents * task_ratio)
        reveal_num = cfg.get("reveal_num", 1.5)
        min_errands = cfg.get("min_errands", 2)
        max_errands = cfg.get("max_errands", 4)
        agent_counter = cfg.get("agent_counter", 3)
        agent_size = cfg.get("agent_size", 1.0)

        # Delay config
        delay_profile = cfg.get("delay_profile", "default")
        delay_cfg = dict(get_default_delay_config())
        delay_cfg["seed"] = seed = cfg.get("seed", i * 137)
        if delay_profile == "frequent":
            delay_cfg.update(pDelay=0.03, minDelay=1, maxDelay=8)
        elif delay_profile == "heavy":
            delay_cfg.update(pDelay=0.05, minDelay=2, maxDelay=10)
        elif delay_profile == "poisson_uniform":
            delay_cfg.update(
                eventModel="poisson",
                minDelay=2,
                maxDelay=8,
                pDelay=0.01,
                durationModel="uniform",
            )
        elif delay_profile == "poisson_gaussian":
            delay_cfg.update(
                eventModel="poisson",
                durationModel="gaussian",
                pDelay=0.0,
                gaussMeanRatio=0.5,
                gaussStdRatio=0.22,
            )
        elif delay_profile == "sparse_long":
            delay_cfg.update(pDelay=0.005, minDelay=5, maxDelay=20)

        name = cfg.get("name", f"{map_name}_{n_agents}agents_{delay_profile}")

        try:
            num_free = create_instance(
                out_dir=out_dir,
                map_path=map_path,
                map_name=map_name,
                n_agents=n_agents,
                n_tasks=n_tasks,
                reveal_num=reveal_num,
                min_errands=min_errands,
                max_errands=max_errands,
                agent_counter=agent_counter,
                agent_size=agent_size,
                delay_config=delay_cfg,
                instance_name=name,
                seed=seed,
            )
            density = n_agents / num_free * 100
            print(
                f"[{i + 1}/{len(configs)}] {name}: {n_agents} agents, "
                f"free={num_free}, density={density:.1f}%, "
                f"delay={delay_profile}"
            )
        except ValueError as e:
            print(f"  SKIP [{i + 1}] {name}: {e}")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--config", "-c", required=True, help="YAML config file")
    parser.add_argument("--out", "-o", required=True, help="Output directory")
    parser.add_argument("--maps", "-m", required=True, help="Maps directory")
    parser.add_argument(
        "--limit", "-n", type=int, default=0, help="Only generate first N instances"
    )
    args = parser.parse_args()

    import yaml

    with open(args.config) as f:
        configs = yaml.safe_load(f)

    if args.limit > 0:
        configs = configs[: args.limit]

    print(f"Generating {len(configs)} instances into {args.out}...")
    os.makedirs(args.out, exist_ok=True)
    create_instance_set(args.out, configs, args.maps)
    print("Done.")
