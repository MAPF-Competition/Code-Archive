#!/usr/bin/env python3
"""Черновая разметка клеток в компоненты для слоя "components" GG-редактора.

Алгоритм: карта режется на тайлы --tile × --tile; связная часть свободных
клеток внутри тайла = компонента (стены режут тайл на куски); затем фрагменты
меньше --min-size итеративно вливаются в соседа с максимальным контактом.
Результат — COMPONENT-блок в solution/guidance_graphs/<map>_component.txt,
который редактор (scripts/visualize_gg.py) подхватывает как стартовую разметку
для ручной доводки, а ComponentTopkScheduler грузит через bridge.

Пример (orz, tile=48 — плато spread-зоны [32,64] на orz S-track):
    python3 scripts/component_draft.py example_problems/game.domain/maps/orz900d.map \
        --tile 48 --min-size 24
"""

from __future__ import annotations

import argparse
from collections import deque
from pathlib import Path


def load_map(map_path: Path) -> tuple[int, int, list[str]]:
    lines = map_path.read_text().splitlines()
    height = width = None
    grid: list[str] = []
    for i, line in enumerate(lines):
        if line.startswith("height"):
            height = int(line.split()[1])
        elif line.startswith("width"):
            width = int(line.split()[1])
        elif line == "map":
            grid = lines[i + 1:i + 1 + height]
            break
    assert height is not None and width is not None and len(grid) == height
    return height, width, grid


def tile_components(height: int, width: int, grid: list[str], tile: int) -> list[int]:
    comp = [-1] * (height * width)
    next_id = 0
    for tile_row in range(0, height, tile):
        for tile_col in range(0, width, tile):
            for x in range(tile_row, min(tile_row + tile, height)):
                for y in range(tile_col, min(tile_col + tile, width)):
                    if grid[x][y] in ("@", "T") or comp[x * width + y] >= 0:
                        continue
                    frontier = deque([(x, y)])
                    comp[x * width + y] = next_id
                    while frontier:
                        cx, cy = frontier.popleft()
                        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                            nx, ny = cx + dx, cy + dy
                            if not (tile_row <= nx < min(tile_row + tile, height)
                                    and tile_col <= ny < min(tile_col + tile, width)):
                                continue
                            if grid[nx][ny] in ("@", "T") or comp[nx * width + ny] >= 0:
                                continue
                            comp[nx * width + ny] = next_id
                            frontier.append((nx, ny))
                    next_id += 1
    return comp


def merge_small(comp: list[int], height: int, width: int, min_size: int) -> list[int]:
    for _ in range(64):
        sizes: dict[int, int] = {}
        for c in comp:
            if c >= 0:
                sizes[c] = sizes.get(c, 0) + 1
        contact: dict[int, dict[int, int]] = {}
        for x in range(height):
            for y in range(width):
                c = comp[x * width + y]
                if c < 0:
                    continue
                for dx, dy in ((1, 0), (0, 1)):
                    nx, ny = x + dx, y + dy
                    if nx < height and ny < width:
                        c2 = comp[nx * width + ny]
                        if c2 >= 0 and c2 != c:
                            contact.setdefault(c, {})[c2] = contact.setdefault(c, {}).get(c2, 0) + 1
                            contact.setdefault(c2, {})[c] = contact.setdefault(c2, {}).get(c, 0) + 1
        remap: dict[int, int] = {}
        for c, size in sizes.items():
            if size < min_size and contact.get(c):
                remap[c] = max(contact[c].items(), key=lambda kv: kv[1])[0]
        if not remap:
            break
        resolved: dict[int, int] = {}
        for c in remap:
            target = remap[c]
            seen = {c}
            while target in remap and target not in seen:
                seen.add(target)
                target = remap[target]
            resolved[c] = target
        comp = [resolved.get(c, c) if c >= 0 else -1 for c in comp]
    dense: dict[int, int] = {}
    for c in comp:
        if c >= 0 and c not in dense:
            dense[c] = len(dense)
    return [dense[c] if c >= 0 else -1 for c in comp]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("map_path", type=Path)
    parser.add_argument("--tile", type=int, default=48)
    parser.add_argument("--min-size", type=int, default=24)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    height, width, grid = load_map(args.map_path)
    comp = tile_components(height, width, grid, args.tile)
    comp = merge_small(comp, height, width, args.min_size)

    components = max(comp) + 1
    edges = set()
    for x in range(height):
        for y in range(width):
            c = comp[x * width + y]
            if c < 0:
                continue
            for dx, dy in ((1, 0), (0, 1)):
                nx, ny = x + dx, y + dy
                if nx < height and ny < width:
                    c2 = comp[nx * width + ny]
                    if c2 >= 0 and c2 != c:
                        edges.add((min(c, c2), max(c, c2)))
    assert components <= 1024, f"components={components} > 1024 (loader cap) — увеличь --tile/--min-size"

    repo = Path(__file__).resolve().parents[1]
    out = args.out or repo / "solution" / "guidance_graphs" / f"{args.map_path.stem}_component.txt"
    with out.open("w", encoding="utf-8") as f:
        f.write("COMPONENT\n")
        f.write(f"{height} {width}\n")
        for x in range(height):
            f.write(" ".join(str(comp[x * width + y]) for y in range(width)) + "\n")
    print(f"{args.map_path.stem}: {components} components, {len(edges)} edges, "
          f"cycles={len(edges) - components + 1} -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
