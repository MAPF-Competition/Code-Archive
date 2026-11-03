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
    grid = [list(line) for line in lines[4:4 + rows]]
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


def obstacle_ratio_for_row(grid, row_idx: int):
    row = grid[row_idx]
    blocked = sum(1 for cell in row if cell in "@T")
    return blocked / max(1, len(row))


def obstacle_ratio_for_col(grid, col_idx: int):
    blocked = sum(1 for row in grid if row[col_idx] in "@T")
    return blocked / max(1, len(grid))


def close_separator_doorways(grid):
    rows = len(grid)
    cols = len(grid[0])
    updated = [row[:] for row in grid]

    separator_rows = [
        r for r in range(rows)
        if obstacle_ratio_for_row(grid, r) >= 0.5
    ]
    separator_cols = [
        c for c in range(cols)
        if obstacle_ratio_for_col(grid, c) >= 0.5
    ]

    for row_idx in separator_rows:
        door_cols = [c for c in range(cols) if grid[row_idx][c] == "."]
        if len(door_cols) <= 1:
            continue
        for offset, col_idx in enumerate(door_cols):
            if offset % 2 == 1:
                updated[row_idx][col_idx] = "@"

    for col_idx in separator_cols:
        door_rows = [r for r in range(rows) if updated[r][col_idx] == "."]
        if len(door_rows) <= 1:
            continue
        for offset, row_idx in enumerate(door_rows):
            if offset % 2 == 1:
                updated[row_idx][col_idx] = "@"

    return updated


def load_agent_locations(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    protected = set()
    for raw in lines[2:]:
        raw = raw.strip()
        if raw:
            protected.add(int(raw))
    return protected


def load_task_locations(path: Path):
    lines = path.read_text(encoding="utf-8").splitlines()
    protected = set()
    for raw in lines[2:]:
        raw = raw.strip()
        if not raw:
            continue
        for token in raw.split(","):
            protected.add(int(token))
    return protected


def apply_protected_doorway_closure(grid, protected_locations):
    updated = close_separator_doorways(grid)
    cols = len(grid[0])
    for location in protected_locations:
        row = location // cols
        col = location % cols
        if 0 <= row < len(grid) and 0 <= col < cols:
            updated[row][col] = grid[row][col]
    return updated


def resolved_input_paths(base_json_path: Path, data):
    updated = json.loads(json.dumps(data))
    for key in ("mapFile", "agentFile", "taskFile"):
        updated[key] = str((base_json_path.parent / updated[key]).resolve())
    return updated


def write_variant_json(base_data, output_path: Path, map_path: Path, team_size=None, delay_override=None):
    data = json.loads(json.dumps(base_data))
    resolved_paths = {
        "mapFile": Path(map_path).resolve(),
        "agentFile": Path(base_data["agentFile"]).resolve(),
        "taskFile": Path(base_data["taskFile"]).resolve(),
    }
    if team_size is not None:
        data["teamSize"] = team_size
    if delay_override is not None:
        data["delayConfig"].update(delay_override)
    for key, absolute in resolved_paths.items():
        data[key] = os.path.relpath(absolute, output_path.parent)
    output_path.write_text(json.dumps(data, indent=4) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--base-json", required=True)
    parser.add_argument("--output-dir", required=True)
    args = parser.parse_args()

    base_json_path = Path(args.base_json).resolve()
    output_dir = Path(args.output_dir).resolve()
    maps_dir = output_dir / "maps"
    inputs_dir = output_dir / "inputs"
    maps_dir.mkdir(parents=True, exist_ok=True)
    inputs_dir.mkdir(parents=True, exist_ok=True)

    raw_base_data = json.loads(base_json_path.read_text(encoding="utf-8"))
    base_data = resolved_input_paths(base_json_path, raw_base_data)
    map_path = Path(base_data["mapFile"])
    agent_path = Path(base_data["agentFile"])
    task_path = Path(base_data["taskFile"])
    rows, cols, grid = load_map(map_path)
    protected_locations = load_agent_locations(agent_path)
    protected_locations.update(load_task_locations(task_path))

    narrow_grid = apply_protected_doorway_closure(grid, protected_locations)
    narrow_map_path = maps_dir / "room-64-64-16-narrowdoor.map"
    save_map(narrow_map_path, rows, cols, narrow_grid)

    delay_override = {"pDelay": 0.02, "minDelay": 20, "maxDelay": 40}
    for team_size in (150, 250):
        prefix = f"room{team_size}"
        write_variant_json(
            base_data,
            inputs_dir / f"{prefix}_base.json",
            map_path,
            team_size=team_size,
        )
        write_variant_json(
            base_data,
            inputs_dir / f"{prefix}_highdelay.json",
            map_path,
            team_size=team_size,
            delay_override=delay_override,
        )
        write_variant_json(
            base_data,
            inputs_dir / f"{prefix}_narrowdoor.json",
            narrow_map_path,
            team_size=team_size,
        )
        write_variant_json(
            base_data,
            inputs_dir / f"{prefix}_narrowdoor_highdelay.json",
            narrow_map_path,
            team_size=team_size,
            delay_override=delay_override,
        )

    print(f"wrote variants to {output_dir}")


if __name__ == "__main__":
    main()
