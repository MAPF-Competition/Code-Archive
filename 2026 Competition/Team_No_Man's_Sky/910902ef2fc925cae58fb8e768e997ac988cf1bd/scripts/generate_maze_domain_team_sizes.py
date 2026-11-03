#!/usr/bin/env python3
"""Regenerate example_problems/maze.domain agents/tasks/json for team sizes beyond the default 40/80.

Existing files (maze-example_40.*, maze-example_80.*) are left untouched: they are the
upstream references. This script produces maze-example_{n}.{agents,tasks,json} for n in
TEAM_SIZES. Map has 666 free cells, so agent starts up to ~250 fit comfortably.
"""

from __future__ import annotations

import json
import random
from pathlib import Path


TEAM_SIZES: tuple[int, ...] = (1, 50, 120, 160, 200, 300, 400, 500, 600)
# Tasks per agent — mirrors the upstream 40→160, 80→320 ratio (4x agents).
TASKS_PER_AGENT = 4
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
    # 0-based linear index: matches Grid::Grid (src/Grid.cpp:59 id = cols * i + j) and
    # start_locs validation in inc/CompetitionSystem.h:32 (grid.map[start_locs[i]]).
    free = [r * w + c for r in range(h) for c in range(w) if grid[r][c] == "."]
    return h, w, free


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    domain = repo / "example_problems/maze.domain"
    map_path = domain / "maps/maze-32-32-2.map"
    agents_dir = domain / "agents"
    tasks_dir = domain / "tasks"
    agents_dir.mkdir(parents=True, exist_ok=True)
    tasks_dir.mkdir(parents=True, exist_ok=True)

    h, w, free = free_cells(map_path)
    rnd = random.Random(20260423)

    delay = {
        "seed": 0,
        "minDelay": 5,
        "maxDelay": 12,
        "eventModel": "bernoulli",
        "pDelay": 0.0003,
        "durationModel": "gaussian",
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

        agent_file = agents_dir / f"maze-example_{n}.agents"
        with agent_file.open("w", encoding="utf-8") as f:
            f.write("# version for LoRR 2026\n")
            f.write(f"{n}\n")
            for c in starts:
                f.write(f"{c}\n")

        num_tasks = max(MIN_TASKS, n * TASKS_PER_AGENT)
        task_file = tasks_dir / f"maze-example_{n}.tasks"
        with task_file.open("w", encoding="utf-8") as f:
            f.write("# version for LoRR 2026\n")
            f.write(f"{num_tasks}\n")
            for _ in range(num_tasks):
                pickup = rnd.choice(free)
                delivery = rnd.choice(free)
                while delivery == pickup:
                    delivery = rnd.choice(free)
                f.write(f"{pickup},{delivery}\n")

        json_path = domain / f"maze-example_{n}.json"
        body = {
            "mapFile": "maps/maze-32-32-2.map",
            "agentFile": f"agents/maze-example_{n}.agents",
            "teamSize": n,
            "taskFile": f"tasks/maze-example_{n}.tasks",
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
