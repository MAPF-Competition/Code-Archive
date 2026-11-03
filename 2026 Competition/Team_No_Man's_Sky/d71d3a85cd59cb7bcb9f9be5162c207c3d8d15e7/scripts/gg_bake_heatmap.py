#!/usr/bin/env python3
"""Pikachu-style offline bake (GG-28): вшить congestion-профиль в GG-дамп.

Двухпроходный цикл БЕЗ этого скрипта уже есть в C++ (LORR_HM_CONGESTION_DUMP на
прогоне 1 → LORR_HM_CONGESTION_LOAD + LORR_HM_CONGESTION_LAMBDA на прогоне 2,
см. shared_env_bridge.cpp). Скрипт закрывает третий шаг — ПОСТОЯННУЮ выпечку:
превращает пару (GG-дамп из LORR_DUMP_GG, .hmprof-профиль) в новый .txt,
который можно закоммитить в solution/guidance_graphs/<map>.txt — eval
авто-загрузит его без каких-либо env-флагов.

Формула — зеркало C++-bake (shared_env_bridge.cpp, HM_CONGESTION):
    penalty(cell) = round(lambda * profile[cell] / profile_max * scale)
    penalty = min(penalty, cap);  FW-вес клетки += penalty (все 4 направления)

Пример:
    python3 scripts/gg_bake_heatmap.py /tmp/warehouse_gg.txt \
        --hmprof /tmp/hmprof_fulfillA.hmprof --lam 6 --scale 4 --cap 8 \
        --out solution/guidance_graphs/warehouse_long_corridor_large.txt
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from visualize_gg import (  # noqa: E402
    BLOCKED_WEIGHT_INTERNAL,
    NUM_ACTIONS,
    NUM_DIRS,
    GGDump,
    parse_dump,
)

FORWARD_ACTION = 0
MAX_PLAIN_WEIGHT = BLOCKED_WEIGHT_INTERNAL - 1


def parse_hmprof(path: Path) -> tuple[int, int, list[float], float]:
    """Читает .hmprof (maybe_dump_congestion_profile): rows, cols, profile, max.

    profile индексируется 1-based pos (как в C++), profile[0] — sentinel.
    """
    with path.open() as f:
        tokens = f.read().split()
    if not tokens or tokens[0] != "HM_CONGESTION_PROFILE":
        raise ValueError(f"{path}: не .hmprof (нет маркера HM_CONGESTION_PROFILE)")
    rows = int(tokens[2])
    cols = int(tokens[3])
    map_size = int(tokens[4])
    if tokens[5] != "TICK" or tokens[7] != "MAX":
        raise ValueError(f"{path}: неожиданный заголовок (TICK/MAX)")
    profile_max = float(tokens[8])
    values = tokens[9:]
    if len(values) != map_size - 1:
        raise ValueError(
            f"{path}: ожидалось {map_size - 1} значений, получено {len(values)}"
        )
    profile = [0.0] * map_size
    for cell in range(1, map_size):
        profile[cell] = float(values[cell - 1])
    return rows, cols, profile, profile_max


def bake(dump: GGDump, profile: list[float], profile_max: float,
         lam: float, scale: float, cap: int) -> tuple[int, int]:
    """Прибавляет penalty к FW-плоскостям дампа in-place; (baked_cells, max_penalty)."""
    baked_cells = 0
    max_penalty = 0
    if profile_max <= 1e-6:
        return baked_cells, max_penalty
    cell_count = dump.rows * dump.cols
    for cell0 in range(cell_count):
        row, col = divmod(cell0, dump.cols)
        if dump.grid[row][col] == "@":
            continue
        norm = profile[cell0 + 1] / profile_max
        if norm <= 0.0:
            continue
        penalty = int(lam * norm * scale + 0.5)
        if cap > 0:
            penalty = min(penalty, cap)
        if penalty == 0:
            continue
        for direction in range(NUM_DIRS):
            weight = dump.weights[direction][FORWARD_ACTION][cell0]
            if weight == BLOCKED_WEIGHT_INTERNAL:
                continue
            dump.weights[direction][FORWARD_ACTION][cell0] = min(
                weight + penalty, MAX_PLAIN_WEIGHT
            )
        baked_cells += 1
        max_penalty = max(max_penalty, penalty)
    return baked_cells, max_penalty


def write_dump(dump: GGDump, path: Path) -> None:
    """Пишет дамп в формате LORR_DUMP_GG (round-trip с C++ operator>>)."""
    with path.open("w") as f:
        f.write(f"MAP_TYPE {dump.map_type}\n")
        f.write(f"MAP_NAME {dump.map_name}\n")
        f.write(f"GUIDANCE_ENABLED {1 if dump.guidance_enabled else 0}\n")
        f.write(f"ROWS {dump.rows}\n")
        f.write(f"COLS {dump.cols}\n")
        f.write("MAP_GRID\n")
        for row in dump.grid:
            f.write(row + "\n")
        f.write("GG\n")
        f.write(f"{dump.rows} {dump.cols}\n")
        for direction in range(NUM_DIRS):
            for action in range(NUM_ACTIONS):
                plane = dump.weights[direction][action]
                f.write(" ".join(
                    "x" if weight == BLOCKED_WEIGHT_INTERNAL else str(weight)
                    for weight in plane
                ))
                f.write("\n")


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Вшить heatmap-профиль в GG-дамп (Pikachu-style offline bake)")
    parser.add_argument("gg_dump", type=Path,
                        help="GG-дамп из LORR_DUMP_GG (или guidance_graphs/*.txt)")
    parser.add_argument("--hmprof", type=Path, required=True,
                        help=".hmprof из LORR_HM_CONGESTION_DUMP (/tmp/hmprof_*.hmprof)")
    parser.add_argument("--lam", type=float, default=6.0,
                        help="вес штрафа (зеркало LORR_HM_CONGESTION_LAMBDA), default 6")
    parser.add_argument("--scale", type=float, default=4.0,
                        help="разрешение штрафа (LORR_HM_CONGESTION_SCALE), default 4")
    parser.add_argument("--cap", type=int, default=8,
                        help="потолок per-cell штрафа (LORR_HM_CONGESTION_CAP, "
                             "0 = без потолка; uint16-HM safety), default 8")
    parser.add_argument("--out", type=Path, required=True,
                        help="куда писать испечённый дамп")
    args = parser.parse_args()

    dump = parse_dump(args.gg_dump)
    rows, cols, profile, profile_max = parse_hmprof(args.hmprof)
    if rows != dump.rows or cols != dump.cols:
        raise SystemExit(
            f"размеры не совпадают: дамп {dump.rows}x{dump.cols}, "
            f"профиль {rows}x{cols}")

    baked_cells, max_penalty = bake(
        dump, profile, profile_max, args.lam, args.scale, args.cap)
    write_dump(dump, args.out)
    print(f"[gg-bake] baked_cells={baked_cells} max_penalty={max_penalty} "
          f"lam={args.lam} scale={args.scale} cap={args.cap} -> {args.out}")


if __name__ == "__main__":
    main()
