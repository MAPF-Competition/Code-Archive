#!/usr/bin/env python3
"""Regenerate example_problems/simple.domain agents/simple_{n}.agents and simple_{n}.json for n=1..9."""

from __future__ import annotations

import json
from pathlib import Path


def main() -> int:
    repo = Path(__file__).resolve().parents[1]
    root = repo / "example_problems/simple.domain"
    agents_dir = root / "agents"
    delay = {
        "seed": 0,
        "minDelay": 1,
        "maxDelay": 5,
        "eventModel": "bernoulli",
        "pDelay": 0.01,
        "poissonLambda": 1.0,
        "durationModel": "uniform",
        "gaussMeanRatio": 0.5,
        "gaussStdRatio": 0.25,
    }
    base = {
        "mapFile": "maps/simple.map",
        "taskFile": "tasks/simple.tasks",
        "numTasksReveal": 2.0,
        "agentCounter": 10,
        "version": "2026 LoRR",
        "agentSize": 1.0,
        "delayConfig": delay,
    }
    agents_dir.mkdir(parents=True, exist_ok=True)
    for n in range(1, 10):
        ap = agents_dir / f"simple_{n}.agents"
        with ap.open("w", encoding="utf-8") as f:
            f.write("# version for LoRR 2024\n")
            f.write(f"{n}\n")
            for k in range(n):
                f.write(f"{k}\n")
        body = dict(base)
        body["agentFile"] = f"agents/simple_{n}.agents"
        body["teamSize"] = n
        jp = root / f"simple_{n}.json"
        with jp.open("w", encoding="utf-8") as f:
            json.dump(body, f, indent=4)
            f.write("\n")
        print(jp.relative_to(repo))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
