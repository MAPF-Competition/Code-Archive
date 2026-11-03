#!/usr/bin/env python3

from __future__ import annotations

import json
import math
import sys
from collections import Counter, defaultdict, deque
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable


ROOT = Path("/home/wbw20/MAPF/src/Start-Kit-main")
EXAMPLE_ROOT = ROOT / "example_problems"
OUTPUT_ROOT = EXAMPLE_ROOT / "map_atlas"

sys.setrecursionlimit(1_000_000)


@dataclass(frozen=True)
class MapData:
    path: Path
    domain: str
    name: str
    width: int
    height: int
    grid: list[str]


@dataclass(frozen=True)
class ExampleConfig:
    json_path: Path
    team_size: int
    agent_counter: int
    num_tasks_reveal: float


def load_map(path: Path) -> MapData:
    lines = path.read_text(encoding="utf-8").splitlines()
    if len(lines) < 5:
        raise ValueError(f"Invalid map file: {path}")
    height = int(lines[1].split()[1])
    width = int(lines[2].split()[1])
    grid = lines[4 : 4 + height]
    return MapData(
        path=path,
        domain=path.parents[1].name,
        name=path.stem,
        width=width,
        height=height,
        grid=grid,
    )


def load_example_config(domain_dir: Path) -> ExampleConfig | None:
    json_files = sorted(p for p in domain_dir.glob("*.json") if p.is_file())
    if not json_files:
        return None
    config_path = json_files[0]
    data = json.loads(config_path.read_text(encoding="utf-8"))
    return ExampleConfig(
        json_path=config_path,
        team_size=int(data.get("teamSize", 0)),
        agent_counter=int(data.get("agentCounter", 0)),
        num_tasks_reveal=float(data.get("numTasksReveal", 0.0)),
    )


def cell_to_xy(cell: int, width: int) -> tuple[int, int]:
    return cell % width, cell // width


def parse_tasks(task_file: Path, width: int) -> tuple[list[int], list[int]]:
    lines = task_file.read_text(encoding="utf-8").splitlines()
    totals: list[int] = []
    errands: list[int] = []
    for line in lines[2:]:
        line = line.strip()
        if not line:
            continue
        cells = [int(part) for part in line.split(",") if part]
        errands.append(len(cells))
        total = 0
        for a, b in zip(cells, cells[1:]):
            ax, ay = cell_to_xy(a, width)
            bx, by = cell_to_xy(b, width)
            total += abs(ax - bx) + abs(ay - by)
        totals.append(total)
    return totals, errands


def percentile(values: list[int], ratio: float) -> int:
    if not values:
        return 0
    values = sorted(values)
    index = min(len(values) - 1, int((len(values) - 1) * ratio))
    return values[index]


def classify_family(map_name: str, domain: str) -> str:
    key = f"{domain}/{map_name}".lower()
    if "maze" in key:
        return "maze"
    if "room" in key:
        return "room"
    if "random" in key:
        return "random"
    if "boston" in key or "city" in key:
        return "city"
    if "warehouse" in key or "fulfill" in key:
        return "warehouse"
    if "iron" in key or "scene_mp" in key:
        return "iron"
    return "game"


def family_risks(family: str) -> list[str]:
    descriptions = {
        "maze": [
            "Narrow bidirectional corridors can create persistent head-on blocking.",
            "A small number of connector cells dominate throughput, so phase control matters more than shortest path greed.",
            "Idle robots left near entrances can quickly freeze whole branches.",
        ],
        "room": [
            "Doorways between rooms are the main bottlenecks; congestion usually forms at room exits rather than inside rooms.",
            "Orthogonal traffic crossing in hallways creates repeated local swap conflicts.",
            "Lane discipline or highway-style bias is often more valuable than deep global replanning.",
        ],
        "random": [
            "The map is globally open, so failures usually come from distributed local conflicts instead of one catastrophic choke point.",
            "Dense agent populations create many small crossing conflicts that slowly drain throughput.",
            "Nearest-task assignment can generate too much criss-cross traffic even when no hard corridor exists.",
        ],
        "city": [
            "Road-network geometry concentrates traffic at intersections, bridges, and sparse connectors.",
            "Long trips amplify assignment mistakes because rerouting is expensive in wall-clock time.",
            "Region-aware balancing and stable directional guidance usually matter more than micro deadlock repair.",
        ],
        "warehouse": [
            "Shelf aisles feed into a smaller set of cross aisles, which creates sustained merge pressure.",
            "Task pickups often cluster in storage bands, so queue spillback from crossings is common.",
            "Leaving idle robots in aisles can reduce effective lane capacity for long periods.",
        ],
        "iron": [
            "The map is large and mostly traversable, so throughput is often limited by long transport commitments rather than pure deadlock.",
            "Sparse structural bottlenecks still matter, but the main risk is locking too many agents into long second-leg deliveries.",
            "Planner time lost on full-population coordination can outweigh the benefit of globally better paths.",
        ],
        "game": [
            "Traversal is uneven: open regions are mixed with a handful of thin road-like connectors.",
            "Hot spots often emerge around terrain funnels and road junctions rather than uniformly across the map.",
            "Large detours are possible, but they can become expensive if assignment ignores regional load balance.",
        ],
    }
    return descriptions[family]


def svg_scale(width: int, height: int) -> int:
    longest = max(width, height)
    if longest <= 80:
        return 10
    if longest <= 300:
        return 4
    if longest <= 800:
        return 2
    return 1


def bucket_size(width: int, height: int) -> int:
    longest = max(width, height)
    if longest <= 80:
        return 4
    if longest <= 300:
        return 8
    if longest <= 800:
        return 16
    return 32


def analyze_map(map_data: MapData, config: ExampleConfig | None) -> dict:
    width, height = map_data.width, map_data.height
    free_cells: list[tuple[int, int]] = []
    free_set: set[tuple[int, int]] = set()
    for y, row in enumerate(map_data.grid):
        for x, cell in enumerate(row):
            if cell not in {"@", "T"}:
                free_cells.append((x, y))
                free_set.add((x, y))

    neighbors: dict[tuple[int, int], list[tuple[int, int]]] = {}
    degree_counter: Counter[int] = Counter()
    for x, y in free_cells:
        items: list[tuple[int, int]] = []
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nxt = (x + dx, y + dy)
            if nxt in free_set:
                items.append(nxt)
        neighbors[(x, y)] = items
        degree_counter[len(items)] += 1

    components: list[int] = []
    seen: set[tuple[int, int]] = set()
    for start in free_cells:
        if start in seen:
            continue
        queue = deque([start])
        seen.add(start)
        size = 0
        while queue:
            curr = queue.popleft()
            size += 1
            for nxt in neighbors[curr]:
                if nxt not in seen:
                    seen.add(nxt)
                    queue.append(nxt)
        components.append(size)
    components.sort(reverse=True)

    order: dict[tuple[int, int], int] = {}
    low: dict[tuple[int, int], int] = {}
    parent: dict[tuple[int, int], tuple[int, int] | None] = {}
    subtree: dict[tuple[int, int], int] = {}
    articulation_scores: dict[tuple[int, int], int] = {}
    timer = 0

    def dfs(node: tuple[int, int]) -> None:
        nonlocal timer
        order[node] = timer
        low[node] = timer
        timer += 1
        subtree[node] = 1
        child_count = 0
        detached_sizes: list[int] = []

        for nxt in neighbors[node]:
            if nxt not in order:
                parent[nxt] = node
                child_count += 1
                dfs(nxt)
                subtree[node] += subtree[nxt]
                low[node] = min(low[node], low[nxt])
                if low[nxt] >= order[node]:
                    detached_sizes.append(subtree[nxt])
            elif parent.get(node) != nxt:
                low[node] = min(low[node], order[nxt])

        if parent.get(node) is None:
            if child_count > 1:
                articulation_scores[node] = sum(detached_sizes) - max(detached_sizes, default=0)
        elif detached_sizes:
            remainder = len(free_cells) - 1 - sum(detached_sizes)
            pieces = detached_sizes + [max(0, remainder)]
            articulation_scores[node] = len(free_cells) - 1 - max(pieces)

    for start in free_cells:
        if start not in order:
            parent[start] = None
            dfs(start)

    articulation_points = set(articulation_scores)
    low_degree = {cell for cell, degree in ((cell, len(neighbors[cell])) for cell in free_cells) if degree <= 2}

    block = bucket_size(width, height)
    bucket_scores: defaultdict[tuple[int, int], int] = defaultdict(int)
    bucket_cells: defaultdict[tuple[int, int], list[tuple[int, int]]] = defaultdict(list)
    for cell in free_cells:
        bucket = (cell[0] // block, cell[1] // block)
        bucket_cells[bucket].append(cell)
        score = 0
        if cell in articulation_points:
            score += 6 + articulation_scores[cell]
        degree = len(neighbors[cell])
        if degree <= 2:
            score += 3
        if degree == 1:
            score += 2
        if score:
            bucket_scores[bucket] += score

    hotspot_entries = sorted(
        (
            (score, bucket, len(bucket_cells[bucket]))
            for bucket, score in bucket_scores.items()
        ),
        reverse=True,
    )[:6]

    task_lengths: list[int] = []
    task_errands: list[int] = []
    if config is not None:
        task_file = config.json_path.parent / "tasks" / config.json_path.name.replace(".json", ".tasks")
        if task_file.exists():
            task_lengths, task_errands = parse_tasks(task_file, width)

    return {
        "family": classify_family(map_data.name, map_data.domain),
        "free_cells": len(free_cells),
        "free_ratio": len(free_cells) / (width * height),
        "components": components,
        "degree_counter": degree_counter,
        "articulation_points": articulation_points,
        "articulation_scores": articulation_scores,
        "low_degree_cells": low_degree,
        "hotspots": hotspot_entries,
        "task_lengths": task_lengths,
        "task_errands": task_errands,
        "config": config,
        "block": block,
    }


def render_svg(map_data: MapData, analysis: dict, output_path: Path) -> None:
    scale = svg_scale(map_data.width, map_data.height)
    width_px = map_data.width * scale
    height_px = map_data.height * scale
    articulation_points = analysis["articulation_points"]
    low_degree = analysis["low_degree_cells"]
    hotspots = analysis["hotspots"]
    block = analysis["block"]

    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width_px}" height="{height_px}" viewBox="0 0 {width_px} {height_px}">',
        f'<rect x="0" y="0" width="{width_px}" height="{height_px}" fill="#f8fafc"/>',
    ]

    for y, row in enumerate(map_data.grid):
        x = 0
        while x < map_data.width:
            if row[x] in {"@", "T"}:
                start = x
                while x + 1 < map_data.width and row[x + 1] in {"@", "T"}:
                    x += 1
                parts.append(
                    f'<rect x="{start * scale}" y="{y * scale}" width="{(x - start + 1) * scale}" height="{scale}" fill="#111827"/>'
                )
            x += 1

    for _, bucket, _ in hotspots[:4]:
        bx, by = bucket
        parts.append(
            f'<rect x="{bx * block * scale}" y="{by * block * scale}" width="{block * scale}" height="{block * scale}" fill="#f59e0b" fill-opacity="0.18" stroke="#d97706" stroke-width="{max(1, scale // 3)}"/>'
        )

    for x, y in low_degree:
        parts.append(
            f'<rect x="{x * scale}" y="{y * scale}" width="{scale}" height="{scale}" fill="#60a5fa" fill-opacity="0.35"/>'
        )

    radius = max(1.5, scale * 0.65)
    for cell in sorted(articulation_points, key=lambda item: analysis["articulation_scores"].get(item, 0), reverse=True)[:80]:
        x, y = cell
        parts.append(
            f'<circle cx="{x * scale + scale / 2:.2f}" cy="{y * scale + scale / 2:.2f}" r="{radius:.2f}" fill="#dc2626" fill-opacity="0.7"/>'
        )

    parts.extend(
        [
            '<g font-family="monospace" font-size="12" fill="#111827">',
            '<rect x="12" y="12" width="242" height="70" rx="4" fill="#ffffff" fill-opacity="0.85" stroke="#cbd5e1"/>',
            '<text x="20" y="30">black: blocked cells</text>',
            '<text x="20" y="46">blue: low-degree corridor cells</text>',
            '<text x="20" y="62">red: articulation bottlenecks</text>',
            '<text x="20" y="78">amber: hotspot buckets</text>',
            '</g>',
            '</svg>',
        ]
    )

    output_path.write_text("\n".join(parts), encoding="utf-8")


def hotspot_lines(analysis: dict, width: int, height: int) -> list[str]:
    lines: list[str] = []
    block = analysis["block"]
    for rank, (score, bucket, bucket_cell_count) in enumerate(analysis["hotspots"], start=1):
        bx, by = bucket
        x0 = bx * block
        y0 = by * block
        x1 = min(width - 1, x0 + block - 1)
        y1 = min(height - 1, y0 + block - 1)
        lines.append(
            f"{rank}. cells x[{x0},{x1}] y[{y0},{y1}] | hotspot score {score} | traversable cells {bucket_cell_count}"
        )
    if not lines:
        lines.append("1. No concentrated structural hotspot was detected.")
    return lines


def task_length_lines(analysis: dict) -> list[str]:
    lengths = analysis["task_lengths"]
    errands = analysis["task_errands"]
    if not lengths:
        return ["- No task file was paired with this map in example_problems."]
    return [
        f"- Example task count inspected: {len(lengths)}",
        f"- Total Manhattan route length: p50={percentile(lengths, 0.5)}, p90={percentile(lengths, 0.9)}, p99={percentile(lengths, 0.99)}",
        f"- Errand count per task: min={min(errands)}, max={max(errands)}, unique={sorted(set(errands))}",
    ]


def build_markdown(map_data: MapData, analysis: dict, output_dir: Path) -> str:
    config = analysis["config"]
    family = analysis["family"]
    degree_counter: Counter[int] = analysis["degree_counter"]
    components = analysis["components"]
    free_cells = analysis["free_cells"]
    total_cells = map_data.width * map_data.height
    density = 0.0 if config is None or free_cells == 0 else config.team_size / free_cells

    lines: list[str] = [
        f"# {map_data.name}",
        "",
        f"- Domain: `{map_data.domain}`",
        f"- Source map: `{map_data.path.relative_to(EXAMPLE_ROOT)}`",
        f"- Render: ![{map_data.name}]({map_data.name}.svg)",
        "",
        "## Geometry Summary",
        "",
        f"- Dimensions: `{map_data.width} x {map_data.height}`",
        f"- Traversable cells: `{free_cells}` / `{total_cells}` ({analysis['free_ratio']:.2%})",
        f"- Connected components: `{len(components)}`",
        f"- Largest component size: `{components[0] if components else 0}`",
        f"- Cell degree distribution: `deg1={degree_counter.get(1, 0)}`, `deg2={degree_counter.get(2, 0)}`, `deg3={degree_counter.get(3, 0)}`, `deg4={degree_counter.get(4, 0)}`",
        f"- Articulation bottlenecks: `{len(analysis['articulation_points'])}`",
    ]

    if config is not None:
        lines.extend(
            [
                f"- Example instance: `{config.json_path.relative_to(EXAMPLE_ROOT)}`",
                f"- Example team size: `{config.team_size}`",
                f"- Example agent counter: `{config.agent_counter}`",
                f"- Example task reveal multiplier: `{config.num_tasks_reveal}`",
                f"- Example agent density over traversable cells: `{density:.3f}`",
            ]
        )

    lines.extend(
        [
            "",
            "## Structural Hotspots",
            "",
            *[f"- {item}" for item in hotspot_lines(analysis, map_data.width, map_data.height)],
            "",
            "## Task-Length Snapshot",
            "",
            *task_length_lines(analysis),
            "",
            "## Expected Runtime Risks",
            "",
            *[f"- {text}" for text in family_risks(family)],
            "",
            "## Interpretation Notes",
            "",
            "- Hotspot score combines articulation impact and low-degree corridor concentration.",
            "- This report is geometry-driven: it highlights where traffic is structurally likely to compress, not where a specific solver already failed.",
            "- Large open maps can still perform poorly even with few hotspots if task assignment creates too much crossing flow.",
            "",
        ]
    )
    return "\n".join(lines)


def write_index(rows: Iterable[tuple[MapData, dict]]) -> None:
    lines = [
        "# Example Problem Map Atlas",
        "",
        "This directory contains one geometry report and one rendered SVG for every map under `example_problems`.",
        "",
        "| Map | Domain | Size | Free ratio | Articulation points | Report |",
        "| --- | --- | --- | --- | ---: | --- |",
    ]
    for map_data, analysis in rows:
        lines.append(
            f"| {map_data.name} | {map_data.domain} | {map_data.width}x{map_data.height} | {analysis['free_ratio']:.2%} | {len(analysis['articulation_points'])} | [{map_data.name}.md]({map_data.name}.md) |"
        )
    lines.append("")
    (OUTPUT_ROOT / "README.md").write_text("\n".join(lines), encoding="utf-8")


def main() -> None:
    OUTPUT_ROOT.mkdir(parents=True, exist_ok=True)
    map_paths = sorted(EXAMPLE_ROOT.glob("*/maps/*.map"))
    rows: list[tuple[MapData, dict]] = []
    for map_path in map_paths:
        map_data = load_map(map_path)
        config = load_example_config(map_path.parents[1])
        analysis = analyze_map(map_data, config)
        svg_path = OUTPUT_ROOT / f"{map_data.name}.svg"
        md_path = OUTPUT_ROOT / f"{map_data.name}.md"
        render_svg(map_data, analysis, svg_path)
        md_path.write_text(build_markdown(map_data, analysis, OUTPUT_ROOT), encoding="utf-8")
        rows.append((map_data, analysis))
    write_index(rows)


if __name__ == "__main__":
    main()
