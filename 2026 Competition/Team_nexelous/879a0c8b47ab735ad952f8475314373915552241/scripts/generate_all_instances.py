#!/usr/bin/env python3
"""Generate 120+ benchmark instances across all available domains."""

import json, os, random, shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_DIR = os.path.join(ROOT, "bench_instances")
os.makedirs(OUT_DIR, exist_ok=True)

random.seed(42)

# Maps we have in example_problems/
MAP_CONFIGS = {
    "random-32": {
        "map_dirs": ["example_problems/random.domain/maps"],
        "pattern": "random-32-32-20.map",
        "dims": (32, 32),
        "free_cells": 400,
    },
    "random-64": {
        "map_dirs": ["generated_instances/random-64-64-10.domain/maps"],
        "pattern": "random-64-64-10.map",
        "dims": (64, 64),
        "free_cells": 1500,
    },
    "maze-32": {
        "map_dirs": ["example_problems/maze.domain/maps"],
        "pattern": "maze-32-32-2.map",
        "dims": (32, 32),
        "free_cells": 200,
    },
    "room-32": {
        "map_dirs": ["example_problems/room.domain/maps"],
        "pattern": "room-32-32-4.map",
        "dims": (32, 32),
        "free_cells": 300,
    },
    "city-256": {
        "map_dirs": [
            "generated_instances/city-boston.domain/maps",
            "example_problems/city.domain/maps",
        ],
        "pattern": "Boston_0_256.map",
        "dims": (256, 256),
        "free_cells": 20000,
    },
    "game-120": {
        "map_dirs": ["generated_instances/game-orz900d.domain/maps"],
        "pattern": "orz900d.map",
        "dims": (120, 120),
        "free_cells": 8000,
    },
}

DELAY_CONFIG = {
    "seed": 0,
    "minDelay": 1,
    "maxDelay": 4,
    "eventModel": "bernoulli",
    "pDelay": 0.01,
    "durationModel": "uniform",
    "gaussMeanRatio": 0.5,
    "gaussStdRatio": 0.22,
}


def find_map(map_config):
    for d in map_config["map_dirs"]:
        path = os.path.join(ROOT, d, map_config["pattern"])
        if os.path.exists(path):
            return d, path
    return None, None


def load_map(path):
    with open(path) as f:
        header = {}
        for _ in range(4):
            line = f.readline().strip()
            if " " in line:
                k, v = line.split(" ", 1)
                header[k] = v
        grid = f.read().strip()
    cols = int(header.get("width", 0))
    rows = int(header.get("height", 0))
    grid = "".join(c for c in grid if c != "\n")
    free_cells = [i for i, ch in enumerate(grid) if ch == "."]
    return cols, rows, free_cells


def generate_agents(num_agents, free_cells, cols):
    chosen = random.sample(free_cells, min(num_agents, len(free_cells)))
    lines = [f"# version for LoRR 2026", str(num_agents)]
    for loc in chosen:
        lines.append(str(loc))
    return "\n".join(lines)


def generate_tasks(num_tasks, free_cells, cols):
    chosen = random.sample(free_cells, min(num_tasks * 2, len(free_cells)))
    lines = [f"# version for LoRR 2026", str(num_tasks)]
    for t in range(num_tasks):
        p = chosen[t * 2 % len(chosen)]
        d = chosen[(t * 2 + 1) % len(chosen)]
        lines.append(f"{p},{d}")
    return "\n".join(lines)


def make_delay_json(map_name, agent_name, task_name, agents, tasks, sim_time):
    return {
        "mapFile": map_name,
        "agentFile": agent_name,
        "teamSize": agents,
        "taskFile": task_name,
        "numTasksReveal": 1.0,
        "version": "2026 LoRR Benchmark",
        "agentCounter": 1000,
        "agentSize": 0.3,
        "delayConfig": DELAY_CONFIG,
    }


total = 0
for domain_id, map_config in MAP_CONFIGS.items():
    map_dir, map_path = find_map(map_config)
    if not map_path:
        print(f"  SKIP {domain_id}: no map found")
        continue

    cols, rows, free_cells = load_map(map_path)

    # Determine agent counts based on map size
    max_agents = map_config["free_cells"]
    if domain_id.startswith("city"):
        agent_counts = [100, 200, 400]
    elif domain_id.startswith("game"):
        agent_counts = [200, 400]
    elif domain_id.startswith("random-64"):
        agent_counts = [100, 200, 400]
    else:
        agent_counts = [50, 100, 200] if max_agents > 150 else [20, 50]

    # Per-agent sim times (shorter for quick benchmarking)
    if domain_id.startswith("city") or domain_id.startswith("game"):
        sim_options = [
            ("short", max_agents // 2),
            ("medium", max_agents),
            ("long", max_agents * 2),
        ]
    else:
        sim_options = [
            ("short", 200),
            ("medium", 400),
            ("long", 800),
        ]

    domain_dir = os.path.join(OUT_DIR, f"{domain_id}.domain")
    maps_dir = os.path.join(domain_dir, "maps")
    agents_dir = os.path.join(domain_dir, "agents")
    tasks_dir = os.path.join(domain_dir, "tasks")
    os.makedirs(maps_dir, exist_ok=True)
    os.makedirs(agents_dir, exist_ok=True)
    os.makedirs(tasks_dir, exist_ok=True)

    # Copy map
    shutil.copy2(map_path, os.path.join(maps_dir, os.path.basename(map_path)))
    map_file = f"maps/{os.path.basename(map_path)}"

    for agents in agent_counts:
        if agents > max_agents:
            continue

        agent_file = f"agents/{domain_id}_{agents}a.agents"
        agent_content = generate_agents(agents, free_cells, cols)
        with open(os.path.join(domain_dir, agent_file), "w") as f:
            f.write(agent_content)

        tasks_options = [(agents * 2, "2x"), (agents * 3, "3x"), (agents * 5, "5x")]
        for n_tasks, task_label in tasks_options:
            if n_tasks * 2 > len(free_cells):
                continue
            task_file = f"tasks/{domain_id}_{agents}a_{n_tasks}t.tasks"
            task_content = generate_tasks(n_tasks, free_cells, cols)
            with open(os.path.join(domain_dir, task_file), "w") as f:
                f.write(task_content)

            for sim_label, sim_time in sim_options:
                name = f"{domain_id}_{agents}a_{n_tasks}t_{sim_label}"
                json_file = f"{name}.json"
                json_content = make_delay_json(
                    map_file, agent_file, task_file, agents, n_tasks, sim_time
                )
                with open(os.path.join(domain_dir, json_file), "w") as f:
                    json.dump(json_content, f, indent=2)
                total += 1

print(f"Generated {total} instances in {OUT_DIR}")
