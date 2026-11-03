#!/usr/bin/env python3

import argparse
import json
import os
from pathlib import Path


def load_map(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    if len(lines) < 4 or not lines[0].startswith("type"):
        raise ValueError(f"unsupported map format: {path}")
    rows = int(lines[1].split()[1])
    cols = int(lines[2].split()[1])
    grid = [list(line) for line in lines[4 : 4 + rows]]
    if len(grid) != rows or any(len(row) != cols for row in grid):
        raise ValueError(f"invalid map dimensions: {path}")
    return rows, cols, grid


def save_map(path: Path, rows: int, cols: int, grid):
    content = [
        "type octile",
        f"height {rows}",
        f"width {cols}",
        "map",
    ]
    content.extend("".join(row) for row in grid)
    path.write_text("\n".join(content) + "\n", encoding="utf-8")


def load_agent_locations(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    locations = []
    for raw in lines[2:]:
        raw = raw.strip()
        if raw:
            locations.append(int(raw))
    return locations


def load_tasks(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    tasks = []
    for raw in lines[2:]:
        raw = raw.strip()
        if raw:
            tasks.append([int(token) for token in raw.split(",") if token])
    return tasks


def build_tiled_grid(grid, tile_rows: int, tile_cols: int):
    rows = len(grid)
    cols = len(grid[0])
    out_rows = rows * tile_rows
    out_cols = cols * tile_cols
    out = []
    for tile_row in range(tile_rows):
        for row in range(rows):
            line = []
            for tile_col in range(tile_cols):
                line.extend(grid[row])
            out.append(line)
    return out_rows, out_cols, out


def tile_offset(tile_index: int, tile_cols: int, rows: int, cols: int):
    tile_row = tile_index // tile_cols
    tile_col = tile_index % tile_cols
    return tile_row * rows, tile_col * cols


def offset_location(location: int, base_cols: int, out_cols: int, row_offset: int, col_offset: int):
    row = location // base_cols
    col = location % base_cols
    return (row + row_offset) * out_cols + (col + col_offset)


def build_agent_locations(base_agents, tile_rows: int, tile_cols: int, base_rows: int, base_cols: int, out_cols: int, team_size: int):
    tile_count = tile_rows * tile_cols
    if team_size > len(base_agents) * tile_count:
        raise ValueError("requested team size exceeds tiled agent capacity")

    tiled_agents = []
    for agent_index in range(team_size):
        tile_index = agent_index % tile_count
        base_index = agent_index // tile_count
        row_offset, col_offset = tile_offset(tile_index, tile_cols, base_rows, base_cols)
        tiled_agents.append(
            offset_location(
                base_agents[base_index],
                base_cols,
                out_cols,
                row_offset,
                col_offset,
            )
        )
    return tiled_agents


def build_tasks(base_tasks, tile_rows: int, tile_cols: int, base_rows: int, base_cols: int, out_cols: int, task_count: int):
    tile_count = tile_rows * tile_cols
    if task_count > len(base_tasks) * tile_count:
        raise ValueError("requested task count exceeds tiled task capacity")

    tiled_tasks = []
    for task_index in range(task_count):
        tile_index = task_index % tile_count
        base_index = task_index // tile_count
        row_offset, col_offset = tile_offset(tile_index, tile_cols, base_rows, base_cols)
        tiled_tasks.append(
            [
                offset_location(location, base_cols, out_cols, row_offset, col_offset)
                for location in base_tasks[base_index]
            ]
        )
    return tiled_tasks


def save_agents(path: Path, locations):
    content = ["# version for LoRR 2026", str(len(locations))]
    content.extend(str(location) for location in locations)
    path.write_text("\n".join(content) + "\n", encoding="utf-8")


def save_tasks(path: Path, tasks):
    content = ["# version for LoRR 2026", str(len(tasks))]
    content.extend(",".join(str(location) for location in task) for task in tasks)
    path.write_text("\n".join(content) + "\n", encoding="utf-8")


def resolved_input_paths(base_json_path: Path, data):
    updated = json.loads(json.dumps(data))
    for key in ("mapFile", "agentFile", "taskFile"):
        updated[key] = str((base_json_path.parent / updated[key]).resolve())
    return updated


def write_input_json(base_data, output_path: Path, map_path: Path, agent_path: Path, task_path: Path, team_size: int):
    data = json.loads(json.dumps(base_data))
    data["teamSize"] = team_size
    for key, absolute in {
        "mapFile": map_path.resolve(),
        "agentFile": agent_path.resolve(),
        "taskFile": task_path.resolve(),
    }.items():
        data[key] = os.path.relpath(absolute, output_path.parent)
    output_path.write_text(json.dumps(data, indent=4) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--base-json", required=True)
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--tile-rows", type=int, default=4)
    parser.add_argument("--tile-cols", type=int, default=4)
    parser.add_argument("--team-size", type=int, default=5000)
    parser.add_argument("--task-count", type=int, default=90000)
    args = parser.parse_args()

    if args.tile_rows <= 0 or args.tile_cols <= 0:
        raise ValueError("tile dimensions must be positive")
    if args.team_size <= 0 or args.task_count <= 0:
        raise ValueError("team size and task count must be positive")

    base_json_path = Path(args.base_json).resolve()
    output_dir = Path(args.output_dir).resolve()
    maps_dir = output_dir / "maps"
    agents_dir = output_dir / "agents"
    tasks_dir = output_dir / "tasks"
    inputs_dir = output_dir / "inputs"
    maps_dir.mkdir(parents=True, exist_ok=True)
    agents_dir.mkdir(parents=True, exist_ok=True)
    tasks_dir.mkdir(parents=True, exist_ok=True)
    inputs_dir.mkdir(parents=True, exist_ok=True)

    raw_base_data = json.loads(base_json_path.read_text(encoding="utf-8"))
    base_data = resolved_input_paths(base_json_path, raw_base_data)

    base_map_path = Path(base_data["mapFile"])
    base_agent_path = Path(base_data["agentFile"])
    base_task_path = Path(base_data["taskFile"])

    base_rows, base_cols, base_grid = load_map(base_map_path)
    base_agents = load_agent_locations(base_agent_path)
    base_tasks = load_tasks(base_task_path)

    out_rows, out_cols, tiled_grid = build_tiled_grid(base_grid, args.tile_rows, args.tile_cols)
    tiled_agents = build_agent_locations(
        base_agents,
        args.tile_rows,
        args.tile_cols,
        base_rows,
        base_cols,
        out_cols,
        args.team_size,
    )
    tiled_tasks = build_tasks(
        base_tasks,
        args.tile_rows,
        args.tile_cols,
        base_rows,
        base_cols,
        out_cols,
        args.task_count,
    )

    map_name = f"warehouse_long_corridor_large_tiled_{args.tile_rows}x{args.tile_cols}.map"
    agent_name = f"fulfill_huge_proxy_{args.team_size}.agents"
    task_name = f"fulfill_huge_proxy_{args.task_count}.tasks"
    input_name = f"fulfill_huge_proxy_{args.team_size}_{args.task_count}.json"

    map_path = maps_dir / map_name
    agent_path = agents_dir / agent_name
    task_path = tasks_dir / task_name
    input_path = inputs_dir / input_name

    save_map(map_path, out_rows, out_cols, tiled_grid)
    save_agents(agent_path, tiled_agents)
    save_tasks(task_path, tiled_tasks)
    write_input_json(
        base_data,
        input_path,
        map_path,
        agent_path,
        task_path,
        args.team_size,
    )

    print(f"map_cells={out_rows * out_cols}")
    print(f"team_size={args.team_size}")
    print(f"task_count={len(tiled_tasks)}")
    print(f"input_json={input_path}")


if __name__ == "__main__":
    main()
