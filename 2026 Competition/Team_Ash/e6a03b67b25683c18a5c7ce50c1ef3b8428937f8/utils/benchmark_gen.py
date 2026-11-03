#!/usr/bin/env python3

import argparse
import json
import os
import random
from collections import deque
from pathlib import Path


###############################################################################
# Map loading
###############################################################################


def load_map(filename):
    with open(filename, "r") as f:
        lines = [line.rstrip("\n") for line in f]

    height = None
    width = None
    map_start = None

    for i, line in enumerate(lines):
        if line.startswith("height"):
            height = int(line.split()[1])
        elif line.startswith("width"):
            width = int(line.split()[1])
        elif line == "map":
            map_start = i + 1
            break

    if height is None or width is None or map_start is None:
        raise RuntimeError("Invalid map format")

    grid = lines[map_start:map_start + height]

    if len(grid) != height:
        raise RuntimeError("Map height mismatch")

    return width, height, grid


def is_free(cell):
    # Standard movingai maps:
    return cell not in '@T'


###############################################################################
# Connected components
###############################################################################


def compute_components(width, height, grid):
    component = [[-1] * width for _ in range(height)]
    components = []

    cid = 0

    for r in range(height):
        for c in range(width):
            if component[r][c] != -1:
                continue

            if not is_free(grid[r][c]):
                continue

            q = deque()
            q.append((r, c))
            component[r][c] = cid

            cells = []

            while q:
                cr, cc = q.popleft()
                cells.append((cr, cc))

                for dr, dc in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                    nr = cr + dr
                    nc = cc + dc

                    if not (0 <= nr < height and 0 <= nc < width):
                        continue

                    if component[nr][nc] != -1:
                        continue

                    if not is_free(grid[nr][nc]):
                        continue

                    component[nr][nc] = cid
                    q.append((nr, nc))

            components.append(cells)
            cid += 1

    return component, components


###############################################################################
# Helpers
###############################################################################


def location(width, row, col):
    return row * width + col


def random_locations(component_cells, count):
    if count <= len(component_cells):
        return random.sample(component_cells, count)
    else:
        # allow duplicates if user requests more locations than available
        return [random.choice(component_cells) for _ in range(count)]


###############################################################################
# Main
###############################################################################


def main():
    parser = argparse.ArgumentParser(formatter_class=argparse.ArgumentDefaultsHelpFormatter)

    parser.add_argument("--name", required=True,
                        help="Problem name")

    parser.add_argument("--map", required=True,
                        help="Path to .map")

    parser.add_argument("--agents", type=int, required=True,
                        help="Number of agents")

    parser.add_argument("--tasks-per-agent", type=float,
                        default=2.0,
                        help="Tasks per agent")

    parser.add_argument("--task-length", type=int,
                        default=1,
                        choices=range(1, 6),
                        metavar="[1-5]",
                        help="Locations per task")

    parser.add_argument("--seed", type=int, default=0)

    parser.add_argument("--min-delay", type=int, default=5)
    parser.add_argument("--max-delay", type=int, default=12)

    parser.add_argument("--p-delay", type=float, default=0.0003)

    parser.add_argument("--event-model",
                        default="bernoulli",
                        choices=["bernoulli", "poisson"])
                        
    parser.add_argument(
        "--num-tasks-reveal",
        type=float,
        default=1.5,
        help="Number of tasks revealed at once."
    )

    parser.add_argument(
        "--agent-counter",
        type=int,
        default=3,
        help="Number of ticks to complete an action."
    )

    args = parser.parse_args()

    random.seed(args.seed)

    width, height, grid = load_map(args.map)

    component_map, components = compute_components(width, height, grid)

    if not components:
        raise RuntimeError("Map contains no traversable cells.")
        
    # Use only the largest connected component.
    largest_component = max(components, key=len)

    # Output directories
    out_dir = Path("out")
    maps_dir = out_dir / "maps"
    agents_dir = out_dir / "agents"
    tasks_dir = out_dir / "tasks"

    maps_dir.mkdir(parents=True, exist_ok=True)
    agents_dir.mkdir(parents=True, exist_ok=True)
    tasks_dir.mkdir(parents=True, exist_ok=True)

    map_name = Path(args.map).name

    ###########################################################################
    # Symlink map
    ###########################################################################

    map_dest = maps_dir / map_name

    # If the user already specified a map inside out/maps, don't do anything.
    if Path(args.map).resolve() != map_dest.resolve() and not map_dest.exists():
        try:
            os.symlink(os.path.abspath(args.map), map_dest)
        except OSError:
            import shutil
            shutil.copy2(args.map, map_dest)

    ###########################################################################
    # Agents
    ###########################################################################

    free_cells = largest_component

    if args.agents > len(free_cells):
        raise RuntimeError(
            f"Requested {args.agents} agents but only "
            f"{len(free_cells)} free cells."
        )

    agent_positions = random.sample(free_cells, args.agents)

    agents_file = agents_dir / f"{args.name}.agents"

    with open(agents_file, "w") as f:
        f.write(f"{args.agents}\n")
        for r, c in agent_positions:
            f.write(f"{location(width, r, c)}\n")

    ###########################################################################
    # Tasks
    ###########################################################################

    num_tasks = round(args.tasks_per_agent * args.agents)

    tasks_file = tasks_dir / f"{args.name}.tasks"

    with open(tasks_file, "w") as f:
        f.write(f"{num_tasks}\n")

        for _ in range(num_tasks):
            locs = random_locations(largest_component, args.task_length)
            
            values = [
                str(location(width, r, c))
                for r, c in locs
            ]

            f.write(",".join(values) + "\n")

    ###########################################################################
    # JSON
    ###########################################################################

    problem = {
        "mapFile": f"maps/{map_name}",
        "agentFile": f"agents/{args.name}.agents",
        "teamSize": args.agents,
        "taskFile": f"tasks/{args.name}.tasks",
        "numTasksReveal": args.num_tasks_reveal,
        "version": "2026 LoRR",
        "agentCounter": args.agent_counter,
        "agentSize": 1.0,
        "delayConfig": {
            "seed": args.seed,
            "minDelay": args.min_delay,
            "maxDelay": args.max_delay,
            "eventModel": args.event_model,
            "pDelay": args.p_delay,
            "durationModel": "gaussian",
            "gaussMeanRatio": 0.5,
            "gaussStdRatio": 0.22,
        },
    }

    json_file = out_dir / f"{args.name}.json"

    with open(json_file, "w") as f:
        json.dump(problem, f, indent=4)

    print(f"Generated problem '{args.name}'")
    print(f"Agents: {args.agents}")
    print(f"Tasks: {num_tasks}")
    print(f"Task length: {args.task_length}")


if __name__ == "__main__":
    main()
