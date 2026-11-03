#!/usr/bin/env python3
"""Наложить решётку направлений (crisscross one-way lattice) поверх базового GG.

Идея: горизонтальные полосы строк чередуют предпочтительное направление (влево/
вправо), вертикальные полосы столбцов — вверх/вниз. Ход FORWARD ПРОТИВ полосы
получает штраф `--penalty` (вес ребра 2/3), ход вдоль — вес 1. Полосы имеют ширину
`--width` строк/столбцов. Существующие one-way запреты базового GG (токены `x`)
сохраняются как есть; стены (вес 0) не трогаются.

Выход:
  * `<out>.txt`  — GG-дамп для LORR_LOAD_GG (тот же формат, что у базового файла:
                   header → GG → `rows cols` → 16 плоскостей dir-outer/action-inner).
  * `<out>.flow` — сетка (свободные='.', стены='#') для gg_editor.html (?flow=),
                   чтобы открыть веса решётки в GG-режиме редактора (?gg=<txt>).

Плоскости FORWARD (line = dir*4, dir: 0=E 1=S 2=W 3=N) переписываются решёткой;
остальные 12 плоскостей копируются из базы дословно.
"""

import argparse
import os
import sys

import numpy as np

BLOCKED_MARK = 4294967295  # UINT32_MAX; в файле сериализуется как 'x'


def read_base(path):
    """Вернуть (header_lines, rows, cols, plane_lines[16]) базового GG."""
    header_lines = []
    with open(path) as handle:
        line = handle.readline()
        while line != "":
            if line.rstrip("\n") == "GG":
                break
            header_lines.append(line.rstrip("\n"))
            line = handle.readline()
        if line == "":
            sys.exit("no GG marker found in base file")
        dims = handle.readline().split()
        rows, cols = int(dims[0]), int(dims[1])
        planes = [handle.readline().rstrip("\n") for _ in range(16)]
    return header_lines, rows, cols, planes


def parse_plane(plane_str):
    """Плоскость → int64 flat (стена=0, blocked=BLOCKED_MARK, вес=значение)."""
    normalized = plane_str.replace("X", "x").replace("x", str(BLOCKED_MARK))
    return np.fromstring(normalized, dtype=np.int64, sep=" ")


def format_plane(arr):
    tokens = " ".join(map(str, arr.tolist()))
    return tokens.replace(str(BLOCKED_MARK), "x")


def build_lattice_planes(rows, cols, width, penalty, base_fw):
    """Вернуть dict dir→flat int64 плоскость FORWARD с наложенной решёткой.

    base_fw[dir] — базовая FORWARD-плоскость (для масок стен/блоков).
    Группа полосы g = (index // width) % 2. Строки: g==0 предпочитают ВЛЕВО (W),
    столбцы: g==0 предпочитают ВВЕРХ (N). Против полосы → вес penalty, вдоль → 1.
    """
    row_group = (np.arange(rows) // width) % 2
    col_group = (np.arange(cols) // width) % 2

    # g==0 строка предпочитает W: ход E — против (penalty), ход W — вдоль (1).
    east_row = np.where(row_group == 0, penalty, 1).astype(np.int64)
    west_row = np.where(row_group == 0, 1, penalty).astype(np.int64)
    # g==0 столбец предпочитает N: ход S — против (penalty), ход N — вдоль (1).
    south_col = np.where(col_group == 0, penalty, 1).astype(np.int64)
    north_col = np.where(col_group == 0, 1, penalty).astype(np.int64)

    lattice = {
        0: np.broadcast_to(east_row[:, None], (rows, cols)).ravel(),   # E
        1: np.broadcast_to(south_col[None, :], (rows, cols)).ravel(),  # S
        2: np.broadcast_to(west_row[:, None], (rows, cols)).ravel(),   # W
        3: np.broadcast_to(north_col[None, :], (rows, cols)).ravel(),  # N
    }

    out = {}
    for direction, lattice_flat in lattice.items():
        base = base_fw[direction]
        wall = base == 0
        blocked = base == BLOCKED_MARK
        plane = np.where(wall, 0, lattice_flat)
        plane = np.where(blocked, BLOCKED_MARK, plane)
        out[direction] = plane
    return out


def write_flow(path, header_lines, rows, cols):
    """Записать .flow: сетка ('.'=свободно, '#'=стена) из MAP_GRID базы."""
    try:
        grid_start = header_lines.index("MAP_GRID") + 1
    except ValueError:
        sys.exit("base header has no MAP_GRID section")
    grid = header_lines[grid_start:grid_start + rows]
    if len(grid) != rows:
        sys.exit(f"MAP_GRID has {len(grid)} rows, expected {rows}")
    with open(path, "w") as handle:
        handle.write(f"{rows} {cols}\n")
        for grid_row in grid:
            flow_row = "".join("#" if ch == "@" else "." for ch in grid_row)
            handle.write(flow_row + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", default="solution/guidance_graphs/scene_mp_2p_01.txt",
                        help="базовый GG-дамп (сохраняем header/грид/блоки)")
    parser.add_argument("--width", type=int, default=1, help="ширина полосы решётки")
    parser.add_argument("--penalty", type=int, default=2,
                        help="вес ребра FORWARD против полосы (вдоль = 1)")
    parser.add_argument("--out", required=True, help="выходной GG .txt")
    parser.add_argument("--flow-out", default=None,
                        help="выходной .flow (по умолчанию <out без .txt>.flow)")
    args = parser.parse_args()

    if args.width < 1:
        sys.exit("--width must be >= 1")
    if args.penalty < 1:
        sys.exit("--penalty must be >= 1")

    header_lines, rows, cols, planes = read_base(args.base)

    fw_lines = {0: 0, 1: 4, 2: 8, 3: 12}  # dir → line index (action FORWARD)
    base_fw = {d: parse_plane(planes[line]) for d, line in fw_lines.items()}
    lattice_planes = build_lattice_planes(rows, cols, args.width, args.penalty, base_fw)

    out_planes = list(planes)  # копия; переписываем только FORWARD-плоскости
    for direction, line in fw_lines.items():
        out_planes[line] = format_plane(lattice_planes[direction])

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w") as handle:
        for header in header_lines:
            handle.write(header + "\n")
        handle.write("GG\n")
        handle.write(f"{rows} {cols}\n")
        for plane in out_planes:
            handle.write(plane + "\n")

    flow_out = args.flow_out or (args.out[:-4] if args.out.endswith(".txt") else args.out) + ".flow"
    write_flow(flow_out, header_lines, rows, cols)

    against = sum(int((lattice_planes[d] == args.penalty).sum()) for d in range(4))
    along = sum(int((lattice_planes[d] == 1).sum()) for d in range(4))
    print(f"wrote {args.out}  ({rows}x{cols}, width={args.width}, penalty={args.penalty})")
    print(f"wrote {flow_out}")
    print(f"FORWARD edges: along(1)={along}  against({args.penalty})={against}")


if __name__ == "__main__":
    main()
