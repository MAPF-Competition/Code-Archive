#!/usr/bin/env python3
import argparse
import collections
import json
import os
from pathlib import Path
import struct
from typing import Deque, Iterable, List, Sequence, Tuple


def parse_map(path: Path) -> tuple[int, int, list[int]]:
    lines = path.read_text(encoding="utf-8").splitlines()
    height = int(lines[1].split()[1])
    width = int(lines[2].split()[1])
    grid_lines = lines[4 : 4 + height]
    grid: list[int] = []
    for row in grid_lines:
        for ch in row:
            grid.append(1 if ch in {"@", "T"} else 0)
    return height, width, grid


def parse_tasks(path: Path) -> list[tuple[int, ...]]:
    tasks: list[tuple[int, ...]] = []
    with path.open(encoding="utf-8") as handle:
        next(handle)
        next(handle)
        for line in handle:
            parts = [int(x) for x in line.strip().split(",") if x.strip()]
            if parts:
                tasks.append(tuple(parts))
    return tasks


def neighbors(loc: int, rows: int, cols: int, grid: Sequence[int]) -> list[int]:
    row = loc // cols
    col = loc % cols
    out: list[int] = []
    if col + 1 < cols and grid[loc + 1] == 0:
        out.append(loc + 1)
    if row + 1 < rows and grid[loc + cols] == 0:
        out.append(loc + cols)
    if col - 1 >= 0 and grid[loc - 1] == 0:
        out.append(loc - 1)
    if row - 1 >= 0 and grid[loc - cols] == 0:
        out.append(loc - cols)
    return out


def compute_map_hash(rows: int, cols: int, grid: Sequence[int]) -> str:
    value = 1469598103934665603
    def mix(x: int) -> None:
        nonlocal value
        value ^= x
        value = (value * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    mix(rows)
    mix(cols)
    for cell in grid:
        mix(cell + 1)
    return format(value, "x")


def bfs_distances(goal: int, rows: int, cols: int, grid: Sequence[int], adjacency: Sequence[list[int]]) -> list[int]:
    max_u16 = 65535
    distances = [max_u16] * len(grid)
    if grid[goal] != 0:
        return distances
    queue: Deque[int] = collections.deque([goal])
    distances[goal] = 0
    while queue:
        curr = queue.popleft()
        base = distances[curr] + 1
        for nxt in adjacency[curr]:
            if base >= distances[nxt]:
                continue
            distances[nxt] = base
            queue.append(nxt)
    return distances


def bfs_path(start: int, goal: int, adjacency: Sequence[list[int]]) -> list[int]:
    if start == goal:
        return [start]
    parent = {start: -1}
    queue: Deque[int] = collections.deque([start])
    while queue:
        curr = queue.popleft()
        for nxt in adjacency[curr]:
            if nxt in parent:
                continue
            parent[nxt] = curr
            if nxt == goal:
                queue.clear()
                break
            queue.append(nxt)
    if goal not in parent:
        return [start]
    path = [goal]
    curr = goal
    while curr != start:
        curr = parent[curr]
        path.append(curr)
    path.reverse()
    return path


def write_u16_array(path: Path, values: Iterable[int]) -> None:
    values_list = list(values)
    with path.open("wb") as handle:
        handle.write(struct.pack("<I", len(values_list)))
        handle.write(struct.pack(f"<{len(values_list)}H", *values_list))


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate LoRR offline asset bundles.")
    parser.add_argument("--input", required=True, help="Problem JSON path")
    parser.add_argument("--output-root", required=True, help="Root directory for fileStoragePath assets")
    parser.add_argument("--hot-limit", type=int, default=256, help="Number of hot endpoints to precompute")
    parser.add_argument("--bias-samples", type=int, default=512, help="Number of task samples for directional bias")
    args = parser.parse_args()

    input_path = Path(args.input)
    data = json.loads(input_path.read_text(encoding="utf-8"))
    base = input_path.parent
    map_path = base / data["mapFile"]
    task_path = base / data["taskFile"]

    rows, cols, grid = parse_map(map_path)
    tasks = parse_tasks(task_path)
    adjacency = [neighbors(loc, rows, cols, grid) if grid[loc] == 0 else [] for loc in range(len(grid))]
    map_hash = compute_map_hash(rows, cols, grid)
    map_name = map_path.stem

    output_dir = Path(args.output_root) / map_name / map_hash
    output_dir.mkdir(parents=True, exist_ok=True)

    first_freq: collections.Counter[int] = collections.Counter()
    all_freq: collections.Counter[int] = collections.Counter()
    for task in tasks:
        if not task:
            continue
        first_freq[task[0]] += 1
        for loc in task:
            all_freq[loc] += 1

    hot_endpoints = [loc for loc, _ in first_freq.most_common(max(0, args.hot_limit))]

    degree = [len(adjacency[loc]) for loc in range(len(grid))]
    max_freq = max(all_freq.values(), default=1)
    cell_penalty: list[int] = [0] * len(grid)
    for loc in range(len(grid)):
        if grid[loc] != 0:
            continue
        corridor_penalty = 4 if degree[loc] <= 2 else 0
        freq_penalty = int(12 * all_freq.get(loc, 0) / max_freq)
        cell_penalty[loc] = min(255, corridor_penalty + freq_penalty)

    directional_usage = [[0, 0, 0, 0] for _ in range(len(grid))]
    if tasks:
        stride = max(1, len(tasks) // max(1, args.bias_samples))
        sampled = tasks[::stride][: args.bias_samples]
        for task in sampled:
            if len(task) < 2:
                continue
            path = bfs_path(task[0], task[-1], adjacency)
            for curr, nxt in zip(path, path[1:]):
                diff = nxt - curr
                direction = 0
                if diff == cols:
                    direction = 1
                elif diff == -1:
                    direction = 2
                elif diff == -cols:
                    direction = 3
                directional_usage[curr][direction] += 1

    directional_penalty: list[int] = []
    for loc in range(len(grid)):
        if grid[loc] != 0:
            directional_penalty.extend([0, 0, 0, 0])
            continue
        best = max(directional_usage[loc], default=0)
        for direction_count in directional_usage[loc]:
            directional_penalty.append(min(255, max(0, best - direction_count)))

    hot_distance_path = output_dir / "hot_distances.bin"
    with hot_distance_path.open("wb") as handle:
        handle.write(struct.pack("<II", len(hot_endpoints), len(grid)))
        for endpoint in hot_endpoints:
            distances = bfs_distances(endpoint, rows, cols, grid, adjacency)
            handle.write(struct.pack("<i", endpoint))
            handle.write(struct.pack(f"<{len(distances)}H", *distances))

    write_u16_array(output_dir / "cell_penalty.bin", cell_penalty)
    write_u16_array(output_dir / "directional_bias.bin", directional_penalty)

    manifest = {
        "assetVersion": 1,
        "plannerVersion": "score-recovery-v1",
        "mapName": map_name,
        "mapHash": map_hash,
        "rows": rows,
        "cols": cols,
        "nodeCount": len(grid),
        "hotEndpoints": hot_endpoints,
        "cellPenaltyFile": "cell_penalty.bin",
        "directionalBiasFile": "directional_bias.bin",
        "hotDistanceFile": "hot_distances.bin",
    }
    (output_dir / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    print(f"Generated assets for {map_name} at {output_dir}")
    print(f"hot_endpoints={len(hot_endpoints)} bias_samples={min(len(tasks), args.bias_samples)}")


if __name__ == "__main__":
    main()
