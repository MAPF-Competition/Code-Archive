#!/usr/bin/env python3
"""Generate rand-A-2/3/4: clones of rand-A with freshly generated tasks.

rand-A (example_problems/random64.domain/rand-A.json) is an eval task on
random-64-64-10 with 1500 agents. These variants keep everything identical —
same map, same agent starts (agents/random-example_1500.agents), same
teamSize/agentCounter/numTasksReveal/delayConfig — and change ONLY the task
stream: each variant gets its own task file with a different RNG seed, so the
pickup/delivery sequence differs while task count (12000) and distribution match
rand-A exactly.

Mirrors the task-generation logic of generate_random64_domain_team_sizes.py.
"""

from __future__ import annotations

import json
import random
from pathlib import Path


VARIANTS: dict[str, int] = {
    "2": 20260706,
    "3": 20260707,
    "4": 20260708,
}
NUM_TASKS = 12000


def free_cells(map_path: Path) -> list[int]:
    lines = map_path.read_text().splitlines()
    height = width = None
    grid: list[str] = []
    for i, line in enumerate(lines):
        if line.startswith("height"):
            height = int(line.split()[1])
        elif line.startswith("width"):
            width = int(line.split()[1])
        elif line == "map":
            grid = [lines[j] for j in range(i + 1, i + 1 + height)]
            break
    assert height is not None and width is not None
    return [r * width + c for r in range(height) for c in range(width) if grid[r][c] == "."]


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    domain = repo / "example_problems/random64.domain"
    map_path = domain / "maps/random-64-64-10.map"
    tasks_dir = domain / "tasks"

    base = json.loads((domain / "rand-A.json").read_text())
    free = free_cells(map_path)

    for suffix, seed in VARIANTS.items():
        rnd = random.Random(seed)
        task_rel = f"tasks/random-example_1500_A{suffix}.tasks"
        task_file = domain / task_rel
        with task_file.open("w", encoding="utf-8") as f:
            f.write("# version for LoRR 2026\n")
            f.write(f"{NUM_TASKS}\n")
            for _ in range(NUM_TASKS):
                pickup = rnd.choice(free)
                delivery = rnd.choice(free)
                while delivery == pickup:
                    delivery = rnd.choice(free)
                f.write(f"{pickup},{delivery}\n")

        body = dict(base)
        body["taskFile"] = task_rel
        json_path = domain / f"rand-A-{suffix}.json"
        with json_path.open("w", encoding="utf-8") as f:
            json.dump(body, f, indent=4)
            f.write("\n")
        print(f"wrote rand-A-{suffix}: {json_path.relative_to(repo)} {task_file.relative_to(repo)}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
