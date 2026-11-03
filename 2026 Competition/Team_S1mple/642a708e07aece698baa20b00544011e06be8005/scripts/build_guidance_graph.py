#!/usr/bin/env python3
"""Build topology-only guidance graph assets from MovingAI map files."""

from __future__ import annotations

import argparse
import glob
import json
from pathlib import Path
from typing import Iterable, List, Tuple


def load_map(path: Path) -> Tuple[int, int, List[int]]:
    lines = [line.rstrip("\n") for line in path.read_text(encoding="utf-8").splitlines()]
    if len(lines) < 4:
        raise ValueError(f"invalid map file: {path}")

    rows = None
    cols = None
    map_index = None
    for idx, line in enumerate(lines):
        lower = line.lower()
        if lower.startswith("height"):
            rows = int(line.split()[-1])
        elif lower.startswith("width"):
            cols = int(line.split()[-1])
        elif lower == "map":
            map_index = idx + 1
            break

    if rows is None or cols is None or map_index is None:
        raise ValueError(f"failed to parse MovingAI map header from {path}")

    grid_lines = lines[map_index : map_index + rows]
    if len(grid_lines) != rows:
        raise ValueError(f"map body row count mismatch in {path}")

    cells: List[int] = []
    for row in grid_lines:
        if len(row) != cols:
            raise ValueError(f"map body width mismatch in {path}")
        for ch in row:
            cells.append(0 if ch in ".SGE" else 1)

    return rows, cols, cells


def neighbors(cell: int, rows: int, cols: int, cells: List[int]) -> List[int]:
    out: List[int] = []
    if cells[cell] != 0:
        return out

    row = cell // cols
    col = cell % cols
    candidates = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    for dr, dc in candidates:
        nr = row + dr
        nc = col + dc
        if nr < 0 or nr >= rows or nc < 0 or nc >= cols:
            continue
        nxt = nr * cols + nc
        if cells[nxt] == 0:
            out.append(nxt)
    out.sort()
    return out


def build_penalties(rows: int, cols: int, cells: List[int]) -> List[dict]:
    degree = [0] * len(cells)
    for cell in range(len(cells)):
        if cells[cell] == 0:
            degree[cell] = len(neighbors(cell, rows, cols, cells))

    edges: List[dict] = []
    for cell in range(len(cells)):
        if cells[cell] != 0:
            continue
        for nxt in neighbors(cell, rows, cols, cells):
            penalty = 0
            if degree[nxt] <= 1:
                penalty += 1
            if degree[nxt] >= 3:
                penalty += 1
            if degree[cell] >= 3 and degree[nxt] >= 3:
                penalty += 1
            edges.append({"from": cell, "to": nxt, "penalty": penalty})
    return edges


def infer_output_path(map_path: Path, output: str | None, output_root: Path) -> Path:
    if output is not None:
        return Path(output)

    domain = map_path.parent.parent.name if map_path.parent.name == "maps" else "manual"
    return output_root / domain / f"{map_path.name}.json"


def collect_input_maps(map_args: List[str], all_example_problems: bool) -> List[Path]:
    maps: List[Path] = []
    for item in map_args:
        path = Path(item)
        if path.is_dir():
            maps.extend(sorted(path.glob("*.map")))
        else:
            maps.append(path)

    if all_example_problems:
        for candidate in sorted(glob.glob("example_problems/*/maps/*.map")):
            maps.append(Path(candidate))

    deduped: List[Path] = []
    seen = set()
    for path in maps:
        resolved = str(path)
        if resolved in seen:
            continue
        seen.add(resolved)
        deduped.append(path)
    return deduped


def build_asset(map_path: Path, output: str | None, output_root: Path) -> Path:
    rows, cols, cells = load_map(map_path)
    edges = build_penalties(rows, cols, cells)

    output_path = infer_output_path(map_path, output, output_root)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    payload = {
        "map_name": map_path.name,
        "rows": rows,
        "cols": cols,
        "default_penalty": 0,
        "edges": edges,
        "metadata": {
            "generator": "build_guidance_graph.py",
            "strategy": "topology-only-v0",
            "version": 1,
        },
    }
    output_path.write_text(json.dumps(payload, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return output_path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("maps", nargs="*", help="Path(s) to MovingAI .map file(s) or map directories")
    parser.add_argument(
        "--output",
        help="Output JSON path. Only valid when building exactly one map.",
    )
    parser.add_argument(
        "--output-root",
        default="assets/guidance",
        help="Output root for default asset placement. Default: assets/guidance",
    )
    parser.add_argument(
        "--all-example-problems",
        action="store_true",
        help="Build assets for every map under example_problems/*/maps/*.map",
    )
    args = parser.parse_args()

    input_maps = collect_input_maps(args.maps, args.all_example_problems)
    if not input_maps:
        parser.error("no input maps provided")
    if args.output is not None and len(input_maps) != 1:
        parser.error("--output can only be used with exactly one input map")

    output_root = Path(args.output_root)
    for map_path in input_maps:
        output_path = build_asset(map_path, args.output, output_root)
        print(output_path)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
