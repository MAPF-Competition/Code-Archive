#!/usr/bin/env python3
"""Генерация .agents и .tasks для тест-системных сценариев из
``solution/readme/test_system.md``.

В репозитории нет файлов под нужное число агентов для:
  * fulfill-A / fulfill-C (N=10000)
  * fulfill-B            (N=5000)
  * bos                  (N=2000)
  * orz                  (N=4000)

Скрипт читает .map, сэмплирует N разных проходимых клеток как стартовые
позиции агентов и tasks_count задач, каждая = K случайных проходимых клеток
(K=2 для iron/bos/orz/random/maze/room, K∈{2,3} для warehouse как в
starter-kit warehouse-файлах).

Сэмплинг детерминированный (фиксированный seed на сценарий), чтобы
воспроизводилось локально. Формат — тот же, что и у starter-kit-файлов:

    # version for LoRR 2026
    <count>
    <id>           # для .agents — одна линия = индекс клетки
    <id1,id2,...>  # для .tasks — список waypoint-индексов через запятую

Запуск:
    python3 scripts/generate_test_system_inputs.py            # все сценарии
    python3 scripts/generate_test_system_inputs.py --only fulfill-A bos
"""

from __future__ import annotations

import argparse
import random
import sys
from pathlib import Path


def repo_root() -> Path:
    return Path(__file__).resolve().parents[1]


def load_free_cells(map_path: Path) -> tuple[int, int, list[int]]:
    """Возвращает (height, width, free_cell_indices).

    Соглашение Grid.cpp: ``@`` и ``T`` — препятствия, всё остальное — проходимо.
    Индекс клетки: ``id = cols * row + col``.
    """
    text = map_path.read_text(encoding="utf-8")
    lines = text.splitlines()
    height = width = -1
    body_start = 0
    for idx, line in enumerate(lines):
        s = line.strip()
        if s.startswith("height "):
            height = int(s.split()[1])
        elif s.startswith("width "):
            width = int(s.split()[1])
        elif s == "map":
            body_start = idx + 1
            break
    if height < 0 or width < 0:
        raise ValueError(f"map header missing in {map_path}: {height=}, {width=}")
    body = lines[body_start : body_start + height]
    if len(body) != height:
        raise ValueError(
            f"{map_path}: expected {height} body rows, got {len(body)}"
        )
    free: list[int] = []
    for r, row in enumerate(body):
        if len(row) < width:
            raise ValueError(
                f"{map_path} row {r}: width {len(row)} < expected {width}"
            )
        for c in range(width):
            ch = row[c]
            if ch != "@" and ch != "T":
                free.append(r * width + c)
    return height, width, free


def write_agents(out: Path, cells: list[int]) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    lines = ["# version for LoRR 2026", str(len(cells))]
    lines.extend(str(c) for c in cells)
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_tasks(out: Path, tasks: list[list[int]]) -> None:
    out.parent.mkdir(parents=True, exist_ok=True)
    lines = ["# version for LoRR 2026", str(len(tasks))]
    lines.extend(",".join(str(c) for c in t) for t in tasks)
    out.write_text("\n".join(lines) + "\n", encoding="utf-8")


def sample_agents(free: list[int], n: int, rng: random.Random) -> list[int]:
    if n > len(free):
        raise ValueError(
            f"agents requested {n} > free cells {len(free)} on map"
        )
    return rng.sample(free, n)


def sample_tasks(
    free: list[int],
    count: int,
    waypoint_distribution: list[int],
    rng: random.Random,
) -> list[list[int]]:
    """Генерит ``count`` задач с числом waypoint-ов из распределения.

    ``waypoint_distribution`` — список длин (например ``[2]`` для все-2,
    ``[2, 3]`` для смеси 50/50). Каждая задача — sample без повторов
    из ``free`` нужной длины.
    """
    if not waypoint_distribution:
        raise ValueError("waypoint_distribution is empty")
    free_len = len(free)
    max_k = max(waypoint_distribution)
    if free_len < max_k:
        raise ValueError(
            f"free cells {free_len} < max waypoints per task {max_k}"
        )
    out: list[list[int]] = []
    for _ in range(count):
        k = rng.choice(waypoint_distribution)
        out.append(rng.sample(free, k))
    return out


# Конфигурация генерации. seed зашит на сценарий — повторный запуск даёт
# те же файлы.
GENERATORS: dict[str, dict] = {
    "fulfill-5000": {
        "map": "example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map",
        "agents_out": "example_problems/warehouse.domain/agents/fulfill-example_5000.agents",
        "tasks_out": "example_problems/warehouse.domain/tasks/fulfill-example_5000.tasks",
        "team_size": 5000,
        "tasks_count": 50000,
        "waypoints": [2, 3],
        "seed": 1100,
    },
    "fulfill-10000": {
        "map": "example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map",
        "agents_out": "example_problems/warehouse.domain/agents/fulfill-example_10000.agents",
        "tasks_out": "example_problems/warehouse.domain/tasks/fulfill-example_10000.tasks",
        "team_size": 10000,
        "tasks_count": 100000,
        "waypoints": [2, 3],
        "seed": 1101,
    },
    "bos-2000": {
        "map": "example_problems/city.domain/maps/Boston_0_256.map",
        "agents_out": "example_problems/city.domain/agents/bos-example_2000.agents",
        "tasks_out": "example_problems/city.domain/tasks/bos-example_2000.tasks",
        "team_size": 2000,
        "tasks_count": 12000,
        "waypoints": [2],
        "seed": 1102,
    },
    "orz-4000": {
        "map": "example_problems/game.domain/maps/orz900d.map",
        "agents_out": "example_problems/game.domain/agents/orz-example_4000.agents",
        "tasks_out": "example_problems/game.domain/tasks/orz-example_4000.tasks",
        "team_size": 4000,
        "tasks_count": 16000,
        "waypoints": [2],
        "seed": 1103,
    },
}


def generate(key: str, cfg: dict, repo: Path, force: bool) -> None:
    map_path = repo / cfg["map"]
    if not map_path.is_file():
        raise FileNotFoundError(f"map not found: {map_path}")

    agents_out = repo / cfg["agents_out"]
    tasks_out = repo / cfg["tasks_out"]
    if not force and agents_out.is_file() and tasks_out.is_file():
        print(f"[skip] {key}: outputs exist (use --force to overwrite)")
        return

    height, width, free = load_free_cells(map_path)
    rng = random.Random(cfg["seed"])
    print(
        f"[gen] {key}: map={map_path.name} {width}x{height} "
        f"free={len(free)} team_size={cfg['team_size']} "
        f"tasks={cfg['tasks_count']} waypoints={cfg['waypoints']}"
    )

    agents = sample_agents(free, cfg["team_size"], rng)
    write_agents(agents_out, agents)

    tasks = sample_tasks(free, cfg["tasks_count"], cfg["waypoints"], rng)
    write_tasks(tasks_out, tasks)

    print(
        f"[gen] {key}: wrote {agents_out.relative_to(repo)} "
        f"({len(agents)} lines), {tasks_out.relative_to(repo)} "
        f"({len(tasks)} lines)"
    )


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument(
        "--only",
        nargs="+",
        choices=sorted(GENERATORS),
        default=None,
        help="Generate only given keys (default: all).",
    )
    ap.add_argument(
        "--force",
        action="store_true",
        help="Overwrite existing .agents/.tasks files.",
    )
    args = ap.parse_args()

    repo = repo_root()
    keys = args.only if args.only else list(GENERATORS)
    for key in keys:
        try:
            generate(key, GENERATORS[key], repo, args.force)
        except (ValueError, FileNotFoundError) as ex:
            print(f"[error] {key}: {ex}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
