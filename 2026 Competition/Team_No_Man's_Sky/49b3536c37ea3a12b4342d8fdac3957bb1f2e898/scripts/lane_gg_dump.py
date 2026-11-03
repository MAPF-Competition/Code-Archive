#!/usr/bin/env python3
"""Lane-GG v2, стадия 3: GG-дамп из поля направлений (.flow со стрелками).

Вход — .flow стадии 2 (стрелки '<>v^', '.' — нейтраль, '#' — стена),
обычно ручная правка *_dirs_manual.flow. Каждой клетке со стрелкой веса
FW назначаются по типу движения относительно стрелки: по стрелке
--w-along, перпендикулярно --w-cross, против --w-against (0 = полный блок,
'x' в дампе), нейтральные клетки --w-neutral во все стороны; --w-wait —
вес ожидания. Повороты: обычный --w-rotate, но поворот, УВОДЯЩИЙ агента от
ориентации вдоль стрелки (в т.ч. кручение из уже-правильной ориентации),
стоит --w-rotate-against (default = --w-against); разворот обратно к потоку
дешёвый. Веса едут в рёбра Graph
(node = pos×ориентация, все действия F/CR/CCR/WAIT), HeuristicMatrix
считает по ним расстояния. Формат вывода — LORR_LOAD_GG (маркер "GG").

При --w-against 0 печатается directed-проверка связности: все свободные
клетки должны оставаться взаимодостижимыми по неблокированным рёбрам.

Danger-зона: опциональная секция "DANGER" во flow (после rows строк
направлений — строка "DANGER", затем rows строк маски: любой символ
кроме '.'/'#'/пробел = danger-клетка). В danger-клетке FW против/поперёк
блокируются (BLOCKED = 'x') — двигаться можно только ВДОЛЬ стрелки. Повороты
НЕ блокируются (агент должен мочь развернуться на курс, иначе over-block и
краш HeuristicMatrix), Wait разрешён. Нейтральная клетка в danger-зоне (без
стрелки) блокирует все FW — там останется только Wait/повороты, движения нет
(ловушка; клади danger только на направленные клетки).
"""

import argparse
import collections
import os

import numpy as np

DIR_VECTORS = [(0, 1), (1, 0), (0, -1), (-1, 0)]
DIR_NAMES = ["E", "S", "W", "N"]
ARROW_VECTORS = {">": (0, 1), "v": (1, 0), "<": (0, -1), "^": (-1, 0)}
ARROW_TO_DIR = {">": 0, "v": 1, "<": 2, "^": 3}
BLOCKED = 0


def angular_distance(direction, target):
    diff = abs(direction - target) % 4
    return min(diff, 4 - diff)


def build_rotate_costs(grid, w_rotate, w_rotate_against):
    """Веса поворотов per (ориентация агента, CR/CCR). В направленной клетке
    поворот, УВОДЯЩИЙ агента от ориентации вдоль стрелки (увеличивающий угловое
    расстояние до along), стоит w_rotate_against; поворот, приближающий к along
    или держащий, — w_rotate. Так штрафуется и кручение из правильной
    ориентации, и вход в against, но разворот обратно к потоку остаётся дешёвым.
    CR: dir -> (dir+1)%4, CCR: dir -> (dir+3)%4. Повороты НЕ блокируются даже в
    danger — агент всегда должен мочь развернуться на курс (иначе over-block)."""
    rows, cols = grid.shape
    free = grid != "#"
    cr = np.full((4, rows, cols), w_rotate, dtype=np.int64)
    ccr = np.full((4, rows, cols), w_rotate, dtype=np.int64)
    for arrow, along_dir in ARROW_TO_DIR.items():
        cells = grid == arrow
        if not cells.any():
            continue
        for direction in range(4):
            now = angular_distance(direction, along_dir)
            if angular_distance((direction + 1) % 4, along_dir) > now:
                cr[direction][cells] = w_rotate_against
            if angular_distance((direction + 3) % 4, along_dir) > now:
                ccr[direction][cells] = w_rotate_against
    cr[:, ~free] = 0
    ccr[:, ~free] = 0
    return cr, ccr


def load_flow(path):
    lines = open(path).read().splitlines()
    rows, cols = (int(v) for v in lines[0].split())
    grid = np.array([list(line.ljust(cols, "#")[:cols]) for line in lines[1:1 + rows]])
    danger = np.zeros((rows, cols), dtype=bool)
    marker = 1 + rows
    if marker < len(lines) and lines[marker].strip() == "DANGER":
        mask_lines = lines[marker + 1: marker + 1 + rows]
        for x, line in enumerate(mask_lines):
            for y, ch in enumerate(line[:cols]):
                danger[x, y] = ch not in (".", "#", " ", "")
    return grid, danger


def build_costs(grid, weights, danger=None):
    rows, cols = grid.shape
    free = grid != "#"
    costs = np.zeros((4, rows, cols), dtype=np.int64)
    costs[:, free] = weights["neutral"]
    for arrow, (arrow_x, arrow_y) in ARROW_VECTORS.items():
        cells = grid == arrow
        if not cells.any():
            continue
        for direction, (dx, dy) in enumerate(DIR_VECTORS):
            dot = arrow_x * dx + arrow_y * dy
            if dot > 0:
                costs[direction][cells] = weights["along"]
            elif dot < 0:
                costs[direction][cells] = weights["against"]
            else:
                costs[direction][cells] = weights["cross"]
    if danger is not None and danger.any():
        for arrow, (arrow_x, arrow_y) in ARROW_VECTORS.items():
            cells = (grid == arrow) & danger
            for direction, (dx, dy) in enumerate(DIR_VECTORS):
                if arrow_x * dx + arrow_y * dy <= 0:
                    costs[direction][cells] = BLOCKED
        neutral_danger = danger & ~np.isin(grid, list(ARROW_VECTORS)) & free
        costs[:, neutral_danger] = BLOCKED
    costs[:, ~free] = 0
    return costs


def find_overblock_cells(grid, costs, cr_costs, ccr_costs):
    """Точная проверка на графе состояний (pos × ориентация), как HeuristicMatrix:
    рёбра — FW (costs[dir] != BLOCKED, целевая free), CR/CCR (cr/ccr != BLOCKED),
    Wait. Клетка, физически достижимая по стенам, но недостижимая НИ в какой
    ориентации, — over-block (GG крашит HM с ASSERT 178). Возвращает список
    таких клеток."""
    rows, cols = grid.shape
    free = grid != "#"
    starts = np.argwhere(free)
    if len(starts) == 0:
        return []
    sx, sy = int(starts[0][0]), int(starts[0][1])

    reached_cell = np.zeros((rows, cols), dtype=bool)
    seen_state = set()
    stack = [(sx, sy, 0)]
    seen_state.add((sx, sy, 0))
    while stack:
        x, y, d = stack.pop()
        reached_cell[x, y] = True
        moves = []
        if cr_costs[d, x, y] != BLOCKED:
            moves.append((x, y, (d + 1) % 4))
        if ccr_costs[d, x, y] != BLOCKED:
            moves.append((x, y, (d + 3) % 4))
        dx, dy = DIR_VECTORS[d]
        nx, ny = x + dx, y + dy
        if costs[d, x, y] != BLOCKED and 0 <= nx < rows and 0 <= ny < cols and free[nx, ny]:
            moves.append((nx, ny, d))
        for state in moves:
            if state not in seen_state:
                seen_state.add(state)
                stack.append(state)

    physical = np.zeros((rows, cols), dtype=bool)
    physical[sx, sy] = True
    pstack = [(sx, sy)]
    while pstack:
        x, y = pstack.pop()
        for dx, dy in DIR_VECTORS:
            nx, ny = x + dx, y + dy
            if 0 <= nx < rows and 0 <= ny < cols and free[nx, ny] and not physical[nx, ny]:
                physical[nx, ny] = True
                pstack.append((nx, ny))

    overblock = physical & ~reached_cell
    return [tuple(int(v) for v in cell) for cell in np.argwhere(overblock)]


def plane_tokens(values, wall_flat):
    return " ".join(
        "0" if wall else ("x" if value == BLOCKED else str(int(value)))
        for value, wall in zip(values, wall_flat))


def dump_gg(path, grid, costs, cr_costs, ccr_costs, w_wait):
    rows, cols = grid.shape
    wall_flat = (grid == "#").reshape(-1)
    with open(path, "w") as handle:
        handle.write("MAP_TYPE AUTO\nMAP_NAME lane_gg\nGUIDANCE_ENABLED 1\n")
        handle.write("GG\n")
        handle.write(f"{rows} {cols}\n")
        wait_line = " ".join("0" if wall else str(w_wait) for wall in wall_flat)
        for direction in range(4):
            handle.write(plane_tokens(costs[direction].reshape(-1), wall_flat))
            handle.write("\n")
            handle.write(plane_tokens(cr_costs[direction].reshape(-1), wall_flat))
            handle.write("\n")
            handle.write(plane_tokens(ccr_costs[direction].reshape(-1), wall_flat))
            handle.write("\n")
            handle.write(wait_line)
            handle.write("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--flow",
                        default="gg_viz/orz900d_lanes2/orz900d_sides_manual_dirs_manual.flow")
    parser.add_argument("--out", default=None,
                        help="default: gg_viz/<basename без .flow>_gg.txt")
    parser.add_argument("--w-along", type=int, default=1, help="FW по стрелке")
    parser.add_argument("--w-cross", type=int, default=1, help="FW перпендикулярно стрелке")
    parser.add_argument("--w-against", type=int, default=8,
                        help="FW против стрелки; 0 = полный блок ('x' в дампе)")
    parser.add_argument("--w-neutral", type=int, default=1,
                        help="FW в нейтральных клетках ('.')")
    parser.add_argument("--w-rotate", type=int, default=1, help="вес CR/CCR (обычный поворот)")
    parser.add_argument("--w-rotate-against", type=int, default=None,
                        help="вес поворота К ориентации против стрелки (default = --w-against); "
                             "0 = полный запрет такого поворота ('x')")
    parser.add_argument("--w-wait", type=int, default=1, help="вес WAIT")
    args = parser.parse_args()

    grid, danger = load_flow(args.flow)
    rows, cols = grid.shape
    free = grid != "#"
    counts = collections.Counter(grid[free].tolist())
    print(f"flow {args.flow}: {rows}x{cols}, free={int(free.sum())}, "
          f"клетки: {dict(sorted(counts.items()))}")
    if danger.any():
        danger_free = int((danger & free).sum())
        danger_neutral = int((danger & (grid == ".")).sum())
        print(f"danger-зона: {danger_free} клеток (повороты и wait свободны, FW только "
              f"вдоль стрелки; нейтральных {danger_neutral} — в них движения нет, ловушка)")

    weights = {"along": args.w_along, "cross": args.w_cross,
               "against": args.w_against, "neutral": args.w_neutral}
    w_rotate_against = args.w_against if args.w_rotate_against is None else args.w_rotate_against
    print(f"веса: along={args.w_along} cross={args.w_cross} against={args.w_against} "
          f"neutral={args.w_neutral} rotate={args.w_rotate} rotate_against={w_rotate_against} "
          f"wait={args.w_wait}")
    costs = build_costs(grid, weights, danger)
    cr_costs, ccr_costs = build_rotate_costs(grid, args.w_rotate, w_rotate_against)

    overblock = find_overblock_cells(grid, costs, cr_costs, ccr_costs)
    if overblock:
        sample = ", ".join(f"({x},{y})" for x, y in overblock[:15])
        print(f"⚠ OVER-BLOCK: {len(overblock)} клеток недостижимы ни в какой ориентации "
              f"(GG крашит HeuristicMatrix ASSERT 178) — сними danger/разблокируй: {sample}")
    else:
        print("over-block проверка (pos×ориентация): OK, все клетки достижимы")

    out_path = args.out or os.path.join(
        os.path.dirname(args.flow),
        os.path.basename(args.flow).replace(".flow", "") + "_gg.txt")
    dump_gg(out_path, grid, costs, cr_costs, ccr_costs, args.w_wait)
    print(f"GG-дамп: {out_path} (грузить через LORR_LOAD_GG)")


if __name__ == "__main__":
    main()
