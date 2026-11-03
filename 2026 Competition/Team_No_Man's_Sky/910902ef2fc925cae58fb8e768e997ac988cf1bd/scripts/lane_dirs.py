#!/usr/bin/env python3
"""Lane-GG v2, стадия 2: направления из ручной двухцветной раскраски полос.

Вход — .flow стадии 1 (обычно *_manual.flow из gg_editor.html): синяя
полоса = {'v','<'}, оранжевая = {'^','>'}, '.' — нейтраль, '#' — стена.

Каждая клетка слушает стены своего цвета. Направление на стене — сглаженная
нормаль контура, повёрнутая на 90° по часовой (правостороннее движение,
стена справа); на изгибах даёт промежуточные повороты. Торцевые рёбра
(пролёт вдоль нормали >> поперечного) получают гандикап, чтобы конец дороги
не топил её середину. Заливка внутри цвета анизотропная: поле направления
дёшево тянется вдоль своего направления и дорого поперёк — полоса
продолжается вдоль дороги, а не расползается вбок. Нейтраль остаётся
нейтралью. Направления в стену чинятся поворотом, счётчики head-on и
wall-feed печатаются.

Выход: <вход>_dirs.flow (смотреть в gg_editor.html, cmode=0) + PNG.
"""

import argparse
import collections
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

import lane_gg2 as lanes

DIR_CHARS = ["<", "v", ">", "^"]
MIN_SEED_CONTOUR = 16
SEED_SMOOTH_RADIUS = 6
MIN_SEED_STRENGTH = 8
DIR_VECTORS = {"<": (0, -1), "v": (1, 0), ">": (0, 1), "^": (-1, 0)}
OPPOSITE_CHAR = {"<": ">", ">": "<", "v": "^", "^": "v"}
BLUE_CHARS = ("v", "<")
ORANGE_CHARS = ("^", ">")
PLOT_ORDER = ["#", "<", ">", "v", "^", "."]
PLOT_COLORS = ["#2C2C2A", "#185FA5", "#D85A30", "#639922", "#7F77DD", "#B4B2A9"]


def load_flow(path):
    lines = open(path).read().splitlines()
    rows, cols = (int(v) for v in lines[0].split())
    grid = np.array([list(line.ljust(cols, "#")[:cols]) for line in lines[1:1 + rows]])
    return grid


def quantize_direction(direction_x, direction_y):
    best_char = None
    best_dot = None
    for char in DIR_CHARS:
        dx, dy = DIR_VECTORS[char]
        dot = direction_x * dx + direction_y * dy
    # deterministic: первый максимум в порядке DIR_CHARS
        if best_dot is None or dot > best_dot:
            best_dot = dot
            best_char = char
    return best_char


def contour_direction_seeds(free, family_grid, window):
    contours = lanes.trace_contours(free)
    h_span, v_span = lanes.straight_spans(free)
    seed_char = np.full(free.shape, " ", dtype="<U1")
    seed_start = np.full(free.shape, lanes.UNREACHED, dtype=np.int32)
    best_strength = np.full(free.shape, -1, dtype=np.int64)
    for loop in contours:
        if len(loop) < MIN_SEED_CONTOUR:
            continue
        length = len(loop)
        edge_family = np.array([family_grid[x, y] for x, y, _ in loop], dtype=np.int8)
        normal_x = np.array([-lanes.SIDE_VECTORS[s][0] for _, _, s in loop], dtype=np.int64)
        normal_y = np.array([-lanes.SIDE_VECTORS[s][1] for _, _, s in loop], dtype=np.int64)
        sum_x = np.zeros(length, dtype=np.int64)
        sum_y = np.zeros(length, dtype=np.int64)
        for index in range(length):
            family = edge_family[index]
            if family == 0:
                continue
            total_x = 0
            total_y = 0
            for offset in range(-window, window + 1):
                neighbor = (index + offset) % length
                if edge_family[neighbor] == family:
                    total_x += normal_x[neighbor]
                    total_y += normal_y[neighbor]
            sum_x[index] = total_x
            sum_y[index] = total_y
        normal_spans, perpendicular_spans = lanes.contour_span_profile(loop, sum_x, sum_y,
                                                                       h_span, v_span)
        handicaps = np.minimum(lanes.HANDICAP_CAP,
                               np.maximum(0, normal_spans - perpendicular_spans))
        edge_char = [quantize_direction(sum_y[index], -sum_x[index])
                     if edge_family[index] != 0 else None
                     for index in range(length)]

        smoothed_char = list(edge_char)
        for index in range(length):
            if edge_char[index] is None:
                continue
            counts = collections.Counter()
            for offset in range(-SEED_SMOOTH_RADIUS, SEED_SMOOTH_RADIUS + 1):
                neighbor = (index + offset) % length
                if edge_char[neighbor] is not None \
                        and edge_family[neighbor] == edge_family[index]:
                    counts[edge_char[neighbor]] += 1
            majority_char, majority_count = counts.most_common(1)[0]
            if majority_count > counts[edge_char[index]]:
                smoothed_char[index] = majority_char

        for index, (cell_x, cell_y, _) in enumerate(loop):
            if smoothed_char[index] is None:
                continue
            strength = int(abs(sum_x[index]) + abs(sum_y[index]))
            if strength < MIN_SEED_STRENGTH:
                continue
            if strength > best_strength[cell_x, cell_y]:
                best_strength[cell_x, cell_y] = strength
                seed_char[cell_x, cell_y] = smoothed_char[index]
                seed_start[cell_x, cell_y] = handicaps[index]

    rows, cols = free.shape
    flips = []
    for cell_x, cell_y in np.argwhere(seed_char != " "):
        own_char = seed_char[cell_x, cell_y]
        own_family = family_grid[cell_x, cell_y]
        counts = collections.Counter()
        for nx in range(max(0, cell_x - 3), min(rows, cell_x + 4)):
            for ny in range(max(0, cell_y - 3), min(cols, cell_y + 4)):
                if seed_char[nx, ny] != " " and family_grid[nx, ny] == own_family:
                    counts[seed_char[nx, ny]] += 1
        majority_char, majority_count = counts.most_common(1)[0]
        if majority_char != own_char and majority_count >= 2 * counts[own_char]:
            flips.append((cell_x, cell_y, majority_char))
    for cell_x, cell_y, majority_char in flips:
        seed_char[cell_x, cell_y] = majority_char
    return seed_char, seed_start


ALONG_COST = 2
DIAGONAL_COST = 5
CROSS_COST = 6


def direction_shift_costs(char):
    axis_x, axis_y = DIR_VECTORS[char]
    costs = []
    for shift_x, shift_y in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
        along = abs(shift_x * axis_x + shift_y * axis_y) > 0
        costs.append(((shift_x, shift_y), ALONG_COST if along else CROSS_COST))
    for shift in [(1, 1), (1, -1), (-1, 1), (-1, -1)]:
        costs.append((shift, DIAGONAL_COST))
    return costs


def flood_directions(family_mask, seed_char, seed_start, chars):
    distances = []
    for char in chars:
        initial = np.where((seed_char == char) & family_mask, seed_start, lanes.UNREACHED)
        distances.append(lanes.wave_distance_from(family_mask, initial,
                                                  direction_shift_costs(char)))
    distance_stack = np.stack(distances)
    nearest = distance_stack.argmin(axis=0)
    reached = distance_stack.min(axis=0) < lanes.UNREACHED
    result = np.full(family_mask.shape, " ", dtype="<U1")
    lookup = np.array(chars)
    cells = family_mask & reached
    result[cells] = lookup[nearest[cells]]
    return result, family_mask & ~reached


def fallback_by_spans(free, family_mask, blue):
    h_span, v_span = lanes.straight_spans(free)
    vertical_road = v_span > h_span
    result = np.full(free.shape, " ", dtype="<U1")
    if blue:
        result[family_mask & vertical_road] = "v"
        result[family_mask & ~vertical_road] = "<"
    else:
        result[family_mask & vertical_road] = "^"
        result[family_mask & ~vertical_road] = ">"
    return result


def fix_wall_feeds(grid, free):
    fixed = 0
    residual = 0
    rows, cols = grid.shape
    for x in range(rows):
        for y in range(cols):
            char = grid[x, y]
            if char not in DIR_VECTORS:
                continue
            dx, dy = DIR_VECTORS[char]
            tx, ty = x + dx, y + dy
            if 0 <= tx < rows and 0 <= ty < cols and free[tx, ty]:
                continue
            replaced = False
            for candidate in DIR_CHARS:
                if candidate in (char, OPPOSITE_CHAR[char]):
                    continue
                cx, cy = DIR_VECTORS[candidate]
                nx, ny = x + cx, y + cy
                if 0 <= nx < rows and 0 <= ny < cols and free[nx, ny]:
                    grid[x, y] = candidate
                    fixed += 1
                    replaced = True
                    break
            if not replaced:
                ox, oy = DIR_VECTORS[OPPOSITE_CHAR[char]]
                nx, ny = x + ox, y + oy
                if 0 <= nx < rows and 0 <= ny < cols and free[nx, ny]:
                    grid[x, y] = OPPOSITE_CHAR[char]
                    fixed += 1
                else:
                    residual += 1
    return fixed, residual


def count_head_on(grid):
    count = 0
    rows, cols = grid.shape
    right = grid[:, 1:]
    left = grid[:, :-1]
    count += int(((left == ">") & (right == "<")).sum())
    down = grid[1:, :]
    up = grid[:-1, :]
    count += int(((up == "v") & (down == "^")).sum())
    return count


def plot_grid(grid, title, out_path, x0=0, y0=0, size_x=None, size_y=None, cell_scale=0.01):
    fragment = grid[x0:x0 + size_x, y0:y0 + size_y] if size_x else grid
    index_grid = np.zeros(fragment.shape, dtype=np.uint8)
    for value, char in enumerate(PLOT_ORDER):
        index_grid[fragment == char] = value
    cmap = ListedColormap(PLOT_COLORS)
    rows, cols = fragment.shape
    fig, axis = plt.subplots(figsize=(cols * cell_scale, rows * cell_scale), dpi=100)
    axis.imshow(index_grid, cmap=cmap, vmin=0, vmax=len(PLOT_COLORS) - 1,
                interpolation="nearest")
    axis.set_title(title, fontsize=10)
    axis.axis("off")
    fig.tight_layout(pad=0.2)
    fig.savefig(out_path)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--paint", default="gg_viz/orz900d_lanes2/orz900d_sides_manual.flow")
    parser.add_argument("--out", default=None, help="default: <paint без .flow>_dirs.flow")
    parser.add_argument("--contour-window", type=int, default=12)
    args = parser.parse_args()

    paint = load_flow(args.paint)
    rows, cols = paint.shape
    free = paint != "#"
    blue_mask = np.isin(paint, BLUE_CHARS)
    orange_mask = np.isin(paint, ORANGE_CHARS)
    neutral_mask = free & ~blue_mask & ~orange_mask
    family_grid = np.zeros(paint.shape, dtype=np.int8)
    family_grid[blue_mask] = 1
    family_grid[orange_mask] = -1
    total_free = int(free.sum())
    print(f"paint {args.paint}: {rows}x{cols}, free={total_free}, "
          f"синих {int(blue_mask.sum())}, оранжевых {int(orange_mask.sum())}, "
          f"нейтральных {int(neutral_mask.sum())}")

    seed_char, seed_start = contour_direction_seeds(free, family_grid, args.contour_window)

    result = np.full(paint.shape, "#", dtype="<U1")
    result[neutral_mask] = "."
    fallback_cells = 0
    for mask, blue in ((blue_mask, True), (orange_mask, False)):
        directions, unreached = flood_directions(mask, seed_char, seed_start, DIR_CHARS)
        filled = directions != " "
        result[filled] = directions[filled]
        if unreached.any():
            fallback = fallback_by_spans(free, unreached, blue)
            cells = fallback != " "
            result[cells] = fallback[cells]
            fallback_cells += int(unreached.sum())

    fixed, residual = fix_wall_feeds(result, free)
    head_on = count_head_on(result)
    direction_counts = collections.Counter(result[np.isin(result, DIR_CHARS)].tolist())
    print(f"направления: {dict(sorted(direction_counts.items()))}, "
          f"fallback {fallback_cells} кл.")
    print(f"wall-feed починено {fixed}, осталось {residual}; head-on пар: {head_on}")

    out_path = args.out or args.paint.replace(".flow", "_dirs.flow")
    with open(out_path, "w") as handle:
        handle.write(f"{rows} {cols}\n")
        handle.write("\n".join("".join(row) for row in result) + "\n")
    print(f"dirs: {out_path}")

    out_dir = os.path.dirname(out_path)
    plot_grid(result, "Стадия 2: направления", os.path.join(out_dir, "stage2_dirs_global.png"))
    plot_grid(result, "Направления, изгиб (395,195)",
              os.path.join(out_dir, "stage2_dirs_zoom0.png"), 395, 195, 60, 100, 0.08)
    print(f"PNG в {out_dir}/")


if __name__ == "__main__":
    main()
