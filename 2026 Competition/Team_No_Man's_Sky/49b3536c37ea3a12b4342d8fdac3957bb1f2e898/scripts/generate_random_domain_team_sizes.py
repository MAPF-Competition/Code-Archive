#!/usr/bin/env python3
"""Regenerate example_problems/random32.domain multi-team JSON/agents (32×20 map, team sizes 200..800)."""

from __future__ import annotations

import json
import random
from pathlib import Path


def free_cells(map_path: Path) -> list[int]:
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
    return [r * w + c for r in range(h) for c in range(w) if grid[r][c] == "."]


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    map_path = repo / "example_problems/random32.domain/maps/random-32-32-20.map"
    domain = repo / "example_problems/random32.domain"
    agents_dir = domain / "agents"
    free = free_cells(map_path)
    need = 800
    if len(free) < need:
        print(f"need {need} free cells, map has {len(free)}", file=__import__("sys").stderr)
        return 1
    rnd = random.Random(20260411)
    order = free[:]
    rnd.shuffle(order)

    delay = {
        "seed": 0,
        "minDelay": 1,
        "maxDelay": 20,
        "eventModel": "bernoulli",
        "pDelay": 0.02,
        "poissonLambda": 2.0,
        "durationModel": "gaussian",
        "gaussMeanRatio": 0.5,
        "gaussStdRatio": 0.35,
    }
    base_json = {
        "mapFile": "maps/random-32-32-20.map",
        "taskFile": "tasks/random_32_32_20.tasks",
        "numTasksReveal": 1.5,
        "agentCounter": 10,
        "version": "2026 LoRR",
        "agentSize": 1.0,
        "delayConfig": delay,
    }
    agents_dir.mkdir(parents=True, exist_ok=True)
    for n in (200, 300, 400, 500, 600, 700, 800):
        cells = order[:n]
        ap = agents_dir / f"random_32_32_20_{n}.agents"
        with ap.open("w", encoding="utf-8") as f:
            f.write("# version for LoRR 2024\n")
            f.write(f"{n}\n")
            for c in cells:
                f.write(f"{c}\n")
        body = dict(base_json)
        body["agentFile"] = f"agents/random_32_32_20_{n}.agents"
        body["teamSize"] = n
        jp = domain / f"random_32_32_20_{n}.json"
        with jp.open("w", encoding="utf-8") as f:
            json.dump(body, f, indent=4)
            f.write("\n")
        print(ap.relative_to(repo), jp.relative_to(repo))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
