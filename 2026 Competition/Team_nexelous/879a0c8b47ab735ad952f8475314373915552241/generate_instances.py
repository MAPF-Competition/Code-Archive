#! /usr/bin/env python3
"""Generate comprehensive lifelong MAPF instance suite.

Generates instances across multiple maps, agent counts, and task densities.
Outputs to generated_instances/ directory.
"""

import os, json, random, sys

random.seed(42)

OUTPUT_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "generated_instances"
)
EXAMPLE_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "example_problems"
)

# Map configurations: (name, map_path, width, height, num_free_approx)
MAPS = [
    ("random-32-32-10", "random.domain/maps/random-32-32-10.map", 32, 32, 922),
    ("random-64-64-10", "random.domain/maps/random-64-64-10.map", 64, 64, 3686),
    ("random-64-64-20", "random.domain/maps/random-64-64-20.map", 64, 64, 3277),
    ("room-64-64-8", "room.domain/maps/room-64-64-8.map", 64, 64, 4096),
    ("maze-32-32-2", "maze.domain/maps/maze-32-32-2.map", 32, 32, 666),
    ("maze-32-32-4", "maze.domain/maps/maze-32-32-4.map", 32, 32, 790),
    ("city-paris", "city.domain/maps/Paris_1_256.map", 256, 256, 48975),
    ("city-boston", "city.domain/maps/Boston_0_256.map", 256, 256, 38576),
    ("game-brc202d", "game.domain/maps/brc202d.map", 256, 256, 29520),
    ("game-orz900d", "game.domain/maps/orz900d.map", 256, 256, 43527),
    ("iron-orz900d", "iron_harvest.domain/maps/orz900d.map", 120, 120, 14400),
]

# Agent count configurations per map size class
AGENTS_SMALL = [50, 100, 200]  # 32x32 maps
AGENTS_MEDIUM = [100, 200, 400]  # 64x64 maps
AGENTS_LARGE = [200, 400, 800]  # 256x256 maps
AGENTS_HUGE = [100, 200, 400]  # 120x120 maps

TASK_MULTIPLIERS = [2, 3, 5]  # numTasksReveal = agents * multiplier


def load_map(map_path):
    """Load .map file and return height, width, free_cells list."""
    full_path = os.path.join(EXAMPLE_DIR, map_path)
    if not os.path.exists(full_path):
        return None
    with open(full_path) as f:
        content = f.read()

    lines = content.strip().split("\n")
    h, w = 0, 0
    header_end = 0
    for i, line in enumerate(lines):
        stripped = line.strip()
        if stripped.startswith("height"):
            h = int(stripped.split()[1])
        elif stripped.startswith("width"):
            w = int(stripped.split()[1])
        elif stripped == "map":
            header_end = i + 1
            break

    if h == 0 or w == 0 or header_end == 0:
        return None

    map_rows = []
    for i in range(header_end, min(header_end + h, len(lines))):
        row = lines[i].strip()
        if len(row) >= w:
            map_rows.append(row[:w])

    if len(map_rows) < h:
        return None

    free_cells = []
    for r, row in enumerate(map_rows):
        for c, ch in enumerate(row):
            if ch == "." or ch == "G" or ch == "S":
                free_cells.append(r * w + c)

    return h, w, free_cells


def run():
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    generated = 0

    for name, map_path, width, height, num_free in MAPS:
        map_info = load_map(map_path)
        if map_info is None:
            continue
        h, w, free_cells = map_info

        # Determine agent counts
        if width <= 32:
            agent_counts = AGENTS_SMALL
        elif width <= 64:
            agent_counts = AGENTS_MEDIUM
        elif width <= 200:
            agent_counts = AGENTS_HUGE
        else:
            agent_counts = AGENTS_LARGE

        sim_time = 500 if width <= 32 else (1000 if width <= 64 else 2000)

        for na in agent_counts:
            if na > len(free_cells) * 0.9:
                continue  # Skip if too dense

            for mult in TASK_MULTIPLIERS:
                ntask = na * mult

                # Create domain subdirectory
                domain_name = name
                domain_dir = os.path.join(OUTPUT_DIR, f"{domain_name}.domain")
                os.makedirs(os.path.join(domain_dir, "maps"), exist_ok=True)
                os.makedirs(os.path.join(domain_dir, "agents"), exist_ok=True)
                os.makedirs(os.path.join(domain_dir, "tasks"), exist_ok=True)

                # Copy map file
                src_map = os.path.join(EXAMPLE_DIR, map_path)
                dst_map = os.path.join(domain_dir, "maps", os.path.basename(map_path))
                if not os.path.exists(dst_map):
                    with open(src_map) as f:
                        map_data = f.read()
                    with open(dst_map, "w") as f:
                        f.write(map_data)

                # Generate agent starts (random from free cells)
                agent_locs = random.sample(free_cells, na)

                agent_filename = f"{domain_name}_{na}a.agents"
                agent_path = os.path.join(domain_dir, "agents", agent_filename)
                with open(agent_path, "w") as f:
                    f.write("# version for LoRR 2026\n")
                    f.write(f"{na}\n")
                    for loc in agent_locs:
                        f.write(f"{loc}\n")

                # Generate tasks (pairs of errand locations)
                task_pairs = [
                    (random.choice(free_cells), random.choice(free_cells))
                    for _ in range(ntask)
                ]

                task_filename = f"{domain_name}_{na}a_{ntask}t.tasks"
                task_path = os.path.join(domain_dir, "tasks", task_filename)
                with open(task_path, "w") as f:
                    f.write("# version for LoRR 2026\n")
                    f.write(f"{ntask}\n")
                    for first, second in task_pairs:
                        f.write(f"{first},{second}\n")

                # Generate JSON problem file
                prob_filename = f"{domain_name}_{na}a_{ntask}t.json"
                prob_path = os.path.join(domain_dir, prob_filename)

                prob_data = {
                    "mapFile": f"maps/{os.path.basename(map_path)}",
                    "agentFile": f"agents/{agent_filename}",
                    "taskFile": f"tasks/{task_filename}",
                    "teamSize": na,
                    "numTasksReveal": ntask,
                    "taskAssignmentStrategy": "roundrobin",
                    "simulationTime": sim_time,
                    "version": "2026 LoRR",
                    "agentCounter": 3,
                    "agentSize": 1.0,
                    "delayConfig": {
                        "seed": 0,
                        "minDelay": 5,
                        "maxDelay": 12,
                        "eventModel": "bernoulli",
                        "pDelay": 0.0003,
                        "durationModel": "gaussian",
                        "gaussMeanRatio": 0.5,
                        "gaussStdRatio": 0.22,
                    },
                }

                with open(prob_path, "w") as f:
                    json.dump(prob_data, f, indent=2)

                generated += 1
                print(
                    f"  [{generated}] {domain_name}_{na}a (map={width}x{height}, tasks={ntask}, sim={sim_time})"
                )

    print(f"\nGenerated {generated} instances in {OUTPUT_DIR}")
    return generated


if __name__ == "__main__":
    run()
