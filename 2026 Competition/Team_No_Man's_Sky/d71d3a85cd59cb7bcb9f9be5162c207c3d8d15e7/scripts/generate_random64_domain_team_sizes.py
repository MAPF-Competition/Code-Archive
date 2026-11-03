#!/usr/bin/env python3
"""Regenerate example_problems/random64.domain agents/tasks/json for extra team sizes.

Existing files (random-example_400.*, random-example_500.*) are left untouched:
they are the upstream references. This script produces
random-example_{n}.{agents,tasks,json} for n in TEAM_SIZES. Map has 3687 free
cells, so agent starts up to ~3500 fit.

Mirrors scripts/generate_room_domain_team_sizes.py; the delayConfig matches the
existing random64-example_*.json (bernoulli events + uniform durations).
"""

from __future__ import annotations

import json
import random
from pathlib import Path


TEAM_SIZES: tuple[int, ...] = (
    1,
    100, 200, 300, 600, 700, 800,
    1000, 1500, 2000, 2500, 3000, 3500,
)
TASKS_PER_AGENT = 8
# Минимум задач, чтобы single-agent smoke-тесты не упирались в их дефицит
# на длинной симуляции (зеркалит upstream random_1.json: 49 задач на 1 агента).
MIN_TASKS = 50


def free_cells(map_path: Path) -> tuple[int, int, list[int]]:
    lines = map_path.read_text().splitlines()
    h = w = None
    grid: list[str] = []
    for i, line in enumerate(lines):
        if line.startswith("height"):
            h = int(line.split()[1])
        elif line.startswith("width"):
            w = int(line.split()[1])
        elif line == "map":
            grid = [lines[j] for j in range(i + 1, i + 1 + h)]
            break
    assert h is not None and w is not None
    free = [r * w + c for r in range(h) for c in range(w) if grid[r][c] == "."]
    return h, w, free


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    domain = repo / "example_problems/random64.domain"
    map_path = domain / "maps/random-64-64-10.map"
    agents_dir = domain / "agents"
    tasks_dir = domain / "tasks"
    agents_dir.mkdir(parents=True, exist_ok=True)
    tasks_dir.mkdir(parents=True, exist_ok=True)

    _, _, free = free_cells(map_path)
    rnd = random.Random(20260424)

    delay = {
        "seed": 0,
        "minDelay": 1,
        "maxDelay": 4,
        "eventModel": "bernoulli",
        "pDelay": 0.01,
        "durationModel": "uniform",
        "gaussMeanRatio": 0.5,
        "gaussStdRatio": 0.22,
    }

    for n in TEAM_SIZES:
        if n > len(free):
            print(f"skip n={n}: need {n} free cells, map has {len(free)}")
            continue
        starts = free[:]
        rnd.shuffle(starts)
        starts = starts[:n]

        agent_file = agents_dir / f"random-example_{n}.agents"
        with agent_file.open("w", encoding="utf-8") as f:
            f.write("# version for LoRR 2026\n")
            f.write(f"{n}\n")
            for c in starts:
                f.write(f"{c}\n")

        num_tasks = max(MIN_TASKS, n * TASKS_PER_AGENT)
        task_file = tasks_dir / f"random-example_{n}.tasks"
        with task_file.open("w", encoding="utf-8") as f:
            f.write("# version for LoRR 2026\n")
            f.write(f"{num_tasks}\n")
            for _ in range(num_tasks):
                pickup = rnd.choice(free)
                delivery = rnd.choice(free)
                while delivery == pickup:
                    delivery = rnd.choice(free)
                f.write(f"{pickup},{delivery}\n")

        json_path = domain / f"random-example_{n}.json"
        body = {
            "mapFile": "maps/random-64-64-10.map",
            "agentFile": f"agents/random-example_{n}.agents",
            "teamSize": n,
            "taskFile": f"tasks/random-example_{n}.tasks",
            "numTasksReveal": 1.5,
            "version": "2026 LoRR",
            "agentCounter": 3,
            "agentSize": 1.0,
            "delayConfig": delay,
        }
        with json_path.open("w", encoding="utf-8") as f:
            json.dump(body, f, indent=4)
            f.write("\n")
        print(f"wrote n={n}: {agent_file.relative_to(repo)} {task_file.relative_to(repo)} {json_path.relative_to(repo)}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
