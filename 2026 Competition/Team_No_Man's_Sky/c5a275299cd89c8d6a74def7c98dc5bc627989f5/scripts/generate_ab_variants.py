#!/usr/bin/env python3
"""Generate maze-A/B и room-A/B variant датасет: -1..-4 на каждый эталон.

Цель — «хороший датасет» вокруг четырёх eval-задач maze-A, maze-B, room-A,
room-B для замера EPIBTX-планировщика на нескольких независимых потоках задач и
разных распределениях по длине. Каждый вариант КЛОНИРУЕТ эталон: та же карта, те
же старты агентов, teamSize, agentCounter, numTasksReveal, delayConfig — меняется
ТОЛЬКО taskFile. Это критично: infer_test_type (solution/src/environment/info.cpp)
классифицирует тест по (map, teamSize, action_cost), поэтому клоны наследуют тот
же per-test config (MAZE_A / MAZE_B / ROOM_A / ROOM_B), отличаясь лишь потоком
задач.

Четыре режима на эталон (все независимо просеяны):
  -1  uniform     — 2 errand'а (pickup, delivery) равномерно по free-клеткам.
  -2  uniform     — то же распределение, ДРУГОЙ seed (ось шума/random).
  -3  short-haul  — 2 errand'а, delivery в пределах BFS-дистанции <= D от pickup
                    (короткое распределение по длине пути).
  -4  multi-stop  — 3..5 errand'ов равномерно (длинное распределение: длинные
                    цепочки задач, длиннее горизонт планировщика).

Задачи в симуляторе циклятся (task_id % tasks.size(), src/TaskManager.cpp), так
что пул не «пересыхает»; размеры POOL_TASKS подобраны выше ожидаемого finished
(maze-A ~407 / maze-B ~931 / room-A ~1365 / room-B ~815), чтобы поток не
повторялся в пределах прогона.

Зеркалит стиль scripts/generate_rand_A_variants.py.
"""

from __future__ import annotations

import argparse
import json
import random
from collections import deque
from pathlib import Path


# base -> (domain-каталог, base json, размер пула задач, BFS-радиус short-haul).
BASES: dict[str, dict] = {
    "maze-A": {
        "domain": "example_problems/maze.domain",
        "base_json": "maze-A.json",
        "pool_tasks": 2000,
        "short_haul_radius": 8,
        "seed": 20260713,
    },
    "maze-B": {
        "domain": "example_problems/maze.domain",
        "base_json": "maze-B.json",
        "pool_tasks": 2000,
        "short_haul_radius": 8,
        "seed": 20260723,
    },
    "room-A": {
        "domain": "example_problems/room.domain",
        "base_json": "room-A.json",
        "pool_tasks": 3000,
        "short_haul_radius": 14,
        "seed": 20260733,
    },
    "room-B": {
        "domain": "example_problems/room.domain",
        "base_json": "room-B.json",
        "pool_tasks": 3000,
        "short_haul_radius": 14,
        "seed": 20260743,
    },
}

MULTI_STOP_MIN = 3
MULTI_STOP_MAX = 5


def load_grid(map_path: Path) -> tuple[int, int, list[str]]:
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
    return height, width, grid


def free_cells(height: int, width: int, grid: list[str]) -> list[int]:
    # 0-based linear index (row*width+col) — как Grid::Grid (src/Grid.cpp).
    return [
        r * width + c
        for r in range(height)
        for c in range(width)
        if grid[r][c] not in ("@", "T")
    ]


def build_adjacency(height: int, width: int, grid: list[str]) -> dict[int, list[int]]:
    def passable(r: int, c: int) -> bool:
        return 0 <= r < height and 0 <= c < width and grid[r][c] not in ("@", "T")

    adjacency: dict[int, list[int]] = {}
    for r in range(height):
        for c in range(width):
            if not passable(r, c):
                continue
            cell = r * width + c
            neighbors: list[int] = []
            for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                nr, nc = r + dr, c + dc
                if passable(nr, nc):
                    neighbors.append(nr * width + nc)
            adjacency[cell] = neighbors
    return adjacency


def cells_within(start: int, adjacency: dict[int, list[int]], max_dist: int) -> list[int]:
    """BFS-множество клеток в пределах max_dist от start (без самого start)."""
    visited = {start}
    frontier = deque([(start, 0)])
    reached: list[int] = []
    while frontier:
        cell, dist = frontier.popleft()
        if dist >= max_dist:
            continue
        for nxt in adjacency[cell]:
            if nxt not in visited:
                visited.add(nxt)
                reached.append(nxt)
                frontier.append((nxt, dist + 1))
    return reached


def distinct_choice(rnd: random.Random, pool: list[int], exclude: int) -> int:
    pick = rnd.choice(pool)
    while pick == exclude:
        pick = rnd.choice(pool)
    return pick


def gen_uniform(rnd: random.Random, free: list[int], count: int) -> list[list[int]]:
    tasks: list[list[int]] = []
    for _ in range(count):
        pickup = rnd.choice(free)
        delivery = distinct_choice(rnd, free, pickup)
        tasks.append([pickup, delivery])
    return tasks


def gen_short_haul(
    rnd: random.Random,
    free: list[int],
    adjacency: dict[int, list[int]],
    radius: int,
    count: int,
) -> list[list[int]]:
    tasks: list[list[int]] = []
    for _ in range(count):
        pickup = rnd.choice(free)
        near = cells_within(pickup, adjacency, radius)
        if near:
            delivery = rnd.choice(near)
        else:
            delivery = distinct_choice(rnd, free, pickup)
        tasks.append([pickup, delivery])
    return tasks


def cells_beyond(
    start: int, adjacency: dict[int, list[int]], min_dist: int, free: list[int]
) -> list[int]:
    """BFS-множество достижимых free-клеток на дистанции >= min_dist от start."""
    dist: dict[int, int] = {start: 0}
    frontier = deque([start])
    while frontier:
        cell = frontier.popleft()
        for nxt in adjacency.get(cell, ()):
            if nxt not in dist:
                dist[nxt] = dist[cell] + 1
                frontier.append(nxt)
    return [c for c in free if dist.get(c, -1) >= min_dist]


def gen_long_haul(
    rnd: random.Random,
    free: list[int],
    adjacency: dict[int, list[int]],
    min_dist: int,
    count: int,
) -> list[list[int]]:
    """2-errand, но delivery на BFS-дистанции >= min_dist от pickup (длинные
    пути → ниже throughput). Зеркало short-haul; ручка калибровки сложности
    task-потока под eval (напр. maze-B eval ~233 тяжелее публичного примера)."""
    tasks: list[list[int]] = []
    for _ in range(count):
        pickup = rnd.choice(free)
        far = cells_beyond(pickup, adjacency, min_dist, free)
        if far:
            delivery = rnd.choice(far)
        else:
            delivery = distinct_choice(rnd, free, pickup)
        tasks.append([pickup, delivery])
    return tasks


def gen_multi_stop(rnd: random.Random, free: list[int], count: int) -> list[list[int]]:
    tasks: list[list[int]] = []
    for _ in range(count):
        num_stops = rnd.randint(MULTI_STOP_MIN, MULTI_STOP_MAX)
        stops: list[int] = [rnd.choice(free)]
        while len(stops) < num_stops:
            stops.append(distinct_choice(rnd, free, stops[-1]))
        tasks.append(stops)
    return tasks


def write_tasks(task_file: Path, tasks: list[list[int]]) -> None:
    with task_file.open("w", encoding="utf-8") as f:
        f.write("# version for LoRR 2026\n")
        f.write(f"{len(tasks)}\n")
        for locs in tasks:
            f.write(",".join(str(loc) for loc in locs) + "\n")


def calibrate_longhaul(base_name: str, radii: list[int]) -> int:
    """Генерит long-haul калибровочные варианты <base>-lh<R> (2-errand, delivery
    BFS>=R) для подгонки сложности task-потока под eval. Регистрируй ключи в
    benchmark.py (TEST_SYSTEM_PARAMS, наследуют параметры base) и прогоняй
    --eval-ticks, ищи R, дающий eval-число."""
    repo = Path(__file__).resolve().parents[1]
    cfg = BASES[base_name]
    domain = repo / cfg["domain"]
    base = json.loads((domain / cfg["base_json"]).read_text())
    map_path = domain / base["mapFile"]
    height, width, grid = load_grid(map_path)
    free = free_cells(height, width, grid)
    adjacency = build_adjacency(height, width, grid)
    pool = cfg["pool_tasks"]
    base_seed = cfg["seed"]
    for radius in radii:
        rnd = random.Random(base_seed + 1000 + radius)
        tasks = gen_long_haul(rnd, free, adjacency, radius, pool)
        task_rel = f"tasks/{base_name}-lh{radius}.tasks"
        write_tasks(domain / task_rel, tasks)
        body = dict(base)
        body["taskFile"] = task_rel
        json_path = domain / f"{base_name}-lh{radius}.json"
        with json_path.open("w", encoding="utf-8") as f:
            json.dump(body, f, indent=4)
            f.write("\n")
        avg = sum(len(t) for t in tasks) / len(tasks)
        print(f"{base_name}-lh{radius} [long-haul R>={radius}]: "
              f"{json_path.relative_to(repo)} ({pool} tasks, avg errands={avg:.2f})")
    return 0


def calibrate_shorthaul(base_name: str, radii: list[int]) -> int:
    """Генерит short-haul калибровочные <base>-sh<R> (2-errand, delivery BFS<=R):
    ЛЕГЧЕ uniform (короче пути) при большем R медленно приближается к uniform.
    Для карт, где eval-поток ЛЕГЧЕ публичного/uniform (напр. room)."""
    repo = Path(__file__).resolve().parents[1]
    cfg = BASES[base_name]
    domain = repo / cfg["domain"]
    base = json.loads((domain / cfg["base_json"]).read_text())
    map_path = domain / base["mapFile"]
    height, width, grid = load_grid(map_path)
    free = free_cells(height, width, grid)
    adjacency = build_adjacency(height, width, grid)
    pool = cfg["pool_tasks"]
    base_seed = cfg["seed"]
    for radius in radii:
        rnd = random.Random(base_seed + 2000 + radius)
        tasks = gen_short_haul(rnd, free, adjacency, radius, pool)
        task_rel = f"tasks/{base_name}-sh{radius}.tasks"
        write_tasks(domain / task_rel, tasks)
        body = dict(base)
        body["taskFile"] = task_rel
        json_path = domain / f"{base_name}-sh{radius}.json"
        with json_path.open("w", encoding="utf-8") as f:
            json.dump(body, f, indent=4)
            f.write("\n")
        print(f"{base_name}-sh{radius} [short-haul R<={radius}]: "
              f"{json_path.relative_to(repo)} ({pool} tasks)")
    return 0


# eval-match рецепт вариантов (planning-47): подгонка task-сложности семей под
# eval-эталоны (2026-07-13, bench_results/task53_evalmatch_variants_*). Каждая
# семья = 5 сэмплов ~eval-сложности (разные сиды), не robustness-спред. Замеряно
# @eval-ticks + per-map delay (maze scale20, room scale1): maze-A/room uniform ≈ eval
# (public/uniform в пределах ±15% seed-шума); maze-B ac5 — uniform=358 ≫ eval233 →
# long-haul R48 (=224). rewrite_ref=True: перезаписать и эталон (maze-B свой поток
# вместо общего maze-example_50.tasks).
EVALMATCH_RECIPE = {
    # maze-A: uniform ≈ eval (public в пределах ±15% seed-шума).
    "maze-A": {"mode": "uniform", "radius": 0, "rewrite_ref": False},
    # maze-B (ac5): uniform=358 ≫ eval233 → long-haul R48 (=224); эталон тоже.
    "maze-B": {"mode": "longhaul", "radius": 48, "rewrite_ref": True},
    # room (ac3/ac10): uniform ТЯЖЕЛЕЕ eval (−11..−17%) → mild short-haul (легче);
    # per-family R (room-A ac3 R150=806, room-B ac10 R130=922 ≈ eval).
    "room-A": {"mode": "shorthaul", "radius": 150, "rewrite_ref": False},
    "room-B": {"mode": "shorthaul", "radius": 130, "rewrite_ref": False},
}


def generate_evalmatch() -> int:
    repo = Path(__file__).resolve().parents[1]
    written: list[str] = []
    for base_name, recipe in EVALMATCH_RECIPE.items():
        cfg = BASES[base_name]
        domain = repo / cfg["domain"]
        base = json.loads((domain / cfg["base_json"]).read_text())
        map_path = domain / base["mapFile"]
        height, width, grid = load_grid(map_path)
        free = free_cells(height, width, grid)
        adjacency = build_adjacency(height, width, grid)
        pool = cfg["pool_tasks"]
        base_seed = cfg["seed"]
        mode = recipe["mode"]
        radius = recipe["radius"]

        def make(rnd: random.Random) -> list[list[int]]:
            if mode == "longhaul":
                return gen_long_haul(rnd, free, adjacency, radius, pool)
            if mode == "shorthaul":
                return gen_short_haul(rnd, free, adjacency, radius, pool)
            return gen_uniform(rnd, free, pool)

        for suffix in ("1", "2", "3", "4"):
            rnd = random.Random(base_seed + 3000 + int(suffix))
            tasks = make(rnd)
            task_rel = f"tasks/{base_name}-{suffix}.tasks"
            write_tasks(domain / task_rel, tasks)
            body = dict(base)
            body["taskFile"] = task_rel
            with (domain / f"{base_name}-{suffix}.json").open("w", encoding="utf-8") as f:
                json.dump(body, f, indent=4)
                f.write("\n")
            written.append(f"{base_name}-{suffix} [{mode}]: task_rel={task_rel}")

        if recipe["rewrite_ref"]:
            rnd = random.Random(base_seed + 3000)
            tasks = make(rnd)
            task_rel = f"tasks/{base_name}-evalref.tasks"
            write_tasks(domain / task_rel, tasks)
            base["taskFile"] = task_rel
            with (domain / cfg["base_json"]).open("w", encoding="utf-8") as f:
                json.dump(base, f, indent=4)
                f.write("\n")
            written.append(f"{base_name} REF [{mode} R>={radius}]: task_rel={task_rel}")

    for line in written:
        print(line)
    return 0


def write_agents(agent_file: Path, starts: list[int]) -> None:
    with agent_file.open("w", encoding="utf-8") as f:
        f.write("# version for LoRR 2026\n")
        f.write(f"{len(starts)}\n")
        for cell in starts:
            f.write(f"{cell}\n")


def gen_distance_buckets(
    rnd: random.Random, free: list[int], width: int, count: int, num_buckets: int
) -> list[list[int]]:
    """Distance-based задачи по бакет-механике официального LoRR-генератора
    (Benchmark-Archive 2024) — реиспользует sample_tasks_distance_buckets из
    generate_test_system_inputs.py (та же функция, что строила fulfill-distB8)."""
    from generate_test_system_inputs import sample_tasks_distance_buckets

    return sample_tasks_distance_buckets(free, width, count, [2], num_buckets, rnd)


# ab-sys суиты «как тест-система» вокруг maze-A/B и room-A/B (та же карта,
# teamSize, agentCounter/timing/delay эталона → infer_test_type наследует
# MAZE_A/MAZE_B/ROOM_A/ROOM_B per-test config). Оси:
#   db1/db2 — distance-based задачи (бакет-механика официального генератора,
#             B=8, 2 errands), эталонные старты, 2 сида;
#   ag1/ag2 — НОВЫЕ старты агентов (teamSize уникальных free-клеток, 2 сида) +
#             «родной» eval-близкий поток задач (mode из EVALMATCH_RECIPE:
#             maze-A uniform, maze-B long-haul R48, room-A/B short-haul R150/130);
#   agdb    — новые старты + distance-based;
#   lh1 (только maze-B) — эталонные старты + long-haul с НОВЫМ сидом (у room и
#             maze-A сид-ось родного потока уже покрыта -1/-2 после --evalmatch).
# Вместе с эталонами и -1/-2 группы maze-ab-sys / room-ab-sys в benchmark.py
# дают по 16 сценариев: сиды × распределение задач × старты.
ABSYS_DIST_BUCKETS = 8
ABSYS_BASES = ("maze-A", "maze-B", "room-A", "room-B")


def generate_absys() -> int:
    repo = Path(__file__).resolve().parents[1]
    written: list[str] = []
    for base_name in ABSYS_BASES:
        cfg = BASES[base_name]
        recipe = EVALMATCH_RECIPE[base_name]
        domain = repo / cfg["domain"]
        base = json.loads((domain / cfg["base_json"]).read_text())
        map_path = domain / base["mapFile"]
        height, width, grid = load_grid(map_path)
        free = free_cells(height, width, grid)
        adjacency = build_adjacency(height, width, grid)
        pool = cfg["pool_tasks"]
        base_seed = cfg["seed"]
        team_size = int(base["teamSize"])

        def native_tasks(rnd: random.Random) -> list[list[int]]:
            if recipe["mode"] == "longhaul":
                return gen_long_haul(rnd, free, adjacency, recipe["radius"], pool)
            if recipe["mode"] == "shorthaul":
                return gen_short_haul(rnd, free, adjacency, recipe["radius"], pool)
            return gen_uniform(rnd, free, pool)

        def dist_tasks(rnd: random.Random) -> list[list[int]]:
            return gen_distance_buckets(rnd, free, width, pool, ABSYS_DIST_BUCKETS)

        variants: list[tuple[str, str, int | None]] = [
            ("db1", "dist", None),
            ("db2", "dist", None),
            ("ag1", "native", 1),
            ("ag2", "native", 2),
            ("agdb", "dist", 3),
        ]
        if base_name == "maze-B":
            variants.insert(0, ("lh1", "native", None))

        for suffix, task_mode, agent_seed in variants:
            rnd = random.Random(base_seed + 5000 + sum(ord(c) for c in suffix))
            tasks = dist_tasks(rnd) if task_mode == "dist" else native_tasks(rnd)
            task_rel = f"tasks/{base_name}-{suffix}.tasks"
            write_tasks(domain / task_rel, tasks)

            body = dict(base)
            body["taskFile"] = task_rel
            if agent_seed is not None:
                agents_rnd = random.Random(base_seed + 7000 + agent_seed)
                starts = agents_rnd.sample(free, team_size)
                agent_rel = f"agents/{base_name}-abs{agent_seed}.agents"
                write_agents(domain / agent_rel, starts)
                body["agentFile"] = agent_rel

            json_path = domain / f"{base_name}-{suffix}.json"
            with json_path.open("w", encoding="utf-8") as f:
                json.dump(body, f, indent=4)
                f.write("\n")
            starts_label = f"starts=abs{agent_seed}" if agent_seed is not None else "starts=ref"
            written.append(
                f"{base_name}-{suffix} [{task_mode}, {starts_label}]: "
                f"{json_path.relative_to(repo)} ({pool} tasks)"
            )

    for line in written:
        print(line)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--evalmatch", action="store_true",
        help="Перегенерить -1..-4 варианты (+ maze-B эталон) на eval-match сложности "
             "по EVALMATCH_RECIPE: uniform для maze-A/room, long-haul R48 для maze-B. "
             "Каждая семья = 5 сэмплов ~eval-сложности. Перезаписывает стандартные -3/-4.",
    )
    parser.add_argument(
        "--longhaul", nargs="+", metavar="ARG",
        help="Калибровка: BASE R1 R2 ... — генерит <BASE>-lh<R> long-haul варианты "
             "(2-errand, delivery BFS>=R) для подгонки task-сложности под eval. "
             "Напр.: --longhaul maze-B 8 12 16 20. Без флага — стандартные 4 варианта.",
    )
    parser.add_argument(
        "--shorthaul", nargs="+", metavar="ARG",
        help="Калибровка: BASE R1 R2 ... — генерит <BASE>-sh<R> short-haul варианты "
             "(2-errand, delivery BFS<=R, ЛЕГЧЕ uniform). Напр.: --shorthaul room-A 20 30 40.",
    )
    parser.add_argument(
        "--absys", action="store_true",
        help="Сгенерить суиту maze-ab-sys вокруг maze-A/maze-B «как тест-система»: "
             "distance-based задачи (бакет-механика официального генератора), новые "
             "старты агентов, сид-оси родных потоков. См. ABSYS-комментарий выше.",
    )
    args = parser.parse_args()
    if args.absys:
        return generate_absys()
    if args.evalmatch:
        return generate_evalmatch()
    if args.longhaul:
        base_name = args.longhaul[0]
        radii = [int(x) for x in args.longhaul[1:]]
        if base_name not in BASES or not radii:
            parser.error(f"--longhaul BASE R1 R2 ...; BASE из {sorted(BASES)}")
        return calibrate_longhaul(base_name, radii)
    if args.shorthaul:
        base_name = args.shorthaul[0]
        radii = [int(x) for x in args.shorthaul[1:]]
        if base_name not in BASES or not radii:
            parser.error(f"--shorthaul BASE R1 R2 ...; BASE из {sorted(BASES)}")
        return calibrate_shorthaul(base_name, radii)

    repo = Path(__file__).resolve().parents[1]
    written: list[str] = []

    for base_name, cfg in BASES.items():
        domain = repo / cfg["domain"]
        base = json.loads((domain / cfg["base_json"]).read_text())
        map_path = domain / base["mapFile"]
        height, width, grid = load_grid(map_path)
        free = free_cells(height, width, grid)
        adjacency = build_adjacency(height, width, grid)
        pool = cfg["pool_tasks"]
        radius = cfg["short_haul_radius"]
        base_seed = cfg["seed"]

        variants = {
            "1": ("uniform", lambda r: gen_uniform(r, free, pool)),
            "2": ("uniform", lambda r: gen_uniform(r, free, pool)),
            "3": ("short-haul", lambda r: gen_short_haul(r, free, adjacency, radius, pool)),
            "4": ("multi-stop", lambda r: gen_multi_stop(r, free, pool)),
        }

        for suffix, (label, make_tasks) in variants.items():
            rnd = random.Random(base_seed + int(suffix))
            tasks = make_tasks(rnd)
            task_rel = f"tasks/{base_name}-{suffix}.tasks"
            write_tasks(domain / task_rel, tasks)

            body = dict(base)
            body["taskFile"] = task_rel
            json_path = domain / f"{base_name}-{suffix}.json"
            with json_path.open("w", encoding="utf-8") as f:
                json.dump(body, f, indent=4)
                f.write("\n")

            errand_counts = [len(t) for t in tasks]
            avg_errands = sum(errand_counts) / len(errand_counts)
            written.append(
                f"{base_name}-{suffix} [{label}]: {json_path.relative_to(repo)} "
                f"({pool} tasks, avg errands={avg_errands:.2f})"
            )

    for line in written:
        print(line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
