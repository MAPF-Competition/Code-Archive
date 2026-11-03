#!/usr/bin/env python3
"""Lane-GG v2, стадия 1: две полосы движения, по цвету на клетку.

Цвет рождается на контурах стен. Каждый контур (замкнутый цикл рёбер
между стеной и свободой) обходится целиком; нормаль стены сглаживается
окном --contour-window вдоль контура, и участок красится по сектору
нормали: юг/восток → синяя полоса ('<'/'v'), север/запад → оранжевая
('>'/'^') — правостороннее движение. Смена цвета на кольце происходит
только там, где крупномасштабная нормаль пересекает диагональ NE/SW
(настоящий угол); зона около диагонали (|nx+ny| <= max(--tie-band,
--tie-ratio * (|nx|+|ny|)) — угловой сектор ~±22° вокруг диагонали)
наследует цвет по непрерывности обхода — лесенки любой пологости и
полки не мигают и не решают сами; короткие дуги (<5 рёбер) вливаются
в соседей. Торцевые рёбра (пролёт вдоль нормали > max(20, 2x
поперечного) — напротив нет встречной стены) не голосуют за цвет:
наследуют его по контуру, как спорные, и стартуют в волне со штрафом —
торец изгиба или перекрёстка не съедает середину дороги, дно тупика
получает U-разворот со сменой цвета посередине. Клетка у стены всегда
получает класс своей стены поверх результата волны.

Дальше клетки заливаются от покрашенных колец почти-евклидовой волной
(веса 2 прямо / 3 диагональ): каждая клетка получает цвет ближайшей
стены, фронты встречаются тонким швом посреди дороги.

Детектор зажатых полос: клетка, у которой с одной стороны стена, а с
противоположной — чужая полоса (и проход по этой оси шире 3 — в проходах
ширины 2-3 полоса толщины 1 легальна), — симптом шва, прижатого к стене.
Печатается как метрика после заливки.

Выход: PNG (глобально + зумы), статистика в stdout и .flow для
scripts/gg_editor.html (двухцветный вид — cmode=2).
"""

import argparse
import collections
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

(WALL, H_NORTH, H_SOUTH, V_WEST, V_EAST) = range(5)
CLASS_NAMES = ["wall", "h-north", "h-south", "v-west", "v-east"]
LANE_BLUE = "#1F6FA8"
LANE_ORANGE = "#C9622F"
CLASS_COLORS = ["#2C2C2A", LANE_BLUE, LANE_ORANGE, LANE_BLUE, LANE_ORANGE]
FLOW_CHARS = ["#", "<", ">", "v", "^"]
SIDE_ORDER = (H_NORTH, V_WEST, H_SOUTH, V_EAST)
UNREACHED = np.int32(2 ** 30)

SIDE_N, SIDE_E, SIDE_S, SIDE_W = range(4)
SIDE_VECTORS = [(-1, 0), (0, 1), (1, 0), (0, -1)]
BLUE_FAMILY, ORANGE_FAMILY = 1, -1
HANDICAP_CAP = 24
END_OPEN_SPAN = 20


def load_map(path):
    with open(path) as handle:
        lines = handle.read().splitlines()
    height = int(lines[1].split()[1])
    width = int(lines[2].split()[1])
    grid = lines[4:4 + height]
    free = np.zeros((height, width), dtype=bool)
    for x, line in enumerate(grid):
        for y, ch in enumerate(line[:width]):
            free[x, y] = (ch == ".")
    return free


STRAIGHT_COST = 2
DIAGONAL_COST = 3
SHIFT_COSTS = [((1, 0), STRAIGHT_COST), ((-1, 0), STRAIGHT_COST),
               ((0, 1), STRAIGHT_COST), ((0, -1), STRAIGHT_COST),
               ((1, 1), DIAGONAL_COST), ((1, -1), DIAGONAL_COST),
               ((-1, 1), DIAGONAL_COST), ((-1, -1), DIAGONAL_COST)]


def shifted(mask, shift_x, shift_y):
    result = np.zeros_like(mask)
    source_x = slice(max(0, -shift_x), mask.shape[0] - max(0, shift_x))
    target_x = slice(max(0, shift_x), mask.shape[0] - max(0, -shift_x))
    source_y = slice(max(0, -shift_y), mask.shape[1] - max(0, shift_y))
    target_y = slice(max(0, shift_y), mask.shape[1] - max(0, -shift_y))
    result[target_x, target_y] = mask[source_x, source_y]
    return result


def wave_distance(free, seeds):
    initial = np.full(free.shape, UNREACHED, dtype=np.int32)
    initial[seeds & free] = 0
    return wave_distance_from(free, initial)


def wave_distance_from(free, initial, shift_costs=SHIFT_COSTS):
    distance = initial.copy()
    distance[~free] = UNREACHED
    seeded = distance < UNREACHED
    max_assigned = int(distance[seeded].max()) if seeded.any() else -1
    value = 0
    while value <= max_assigned:
        frontier = distance == value
        if frontier.any():
            for (shift_x, shift_y), cost in shift_costs:
                candidate = shifted(frontier, shift_x, shift_y) & free
                improved = candidate & (distance > value + cost)
                if improved.any():
                    distance[improved] = value + cost
                    max_assigned = max(max_assigned, value + cost)
        value += 1
    return distance


def wave_classes(free, seed_class, seed_start):
    distance_stack = np.stack([
        wave_distance_from(free, np.where(seed_class == class_id, seed_start, UNREACHED))
        for class_id in SIDE_ORDER])
    nearest_index = distance_stack.argmin(axis=0)
    side_for_index = np.array(SIDE_ORDER, dtype=np.uint8)
    result = np.full(free.shape, WALL, dtype=np.uint8)
    result[free] = side_for_index[nearest_index[free]]
    seeded = seed_class != WALL
    result[seeded] = seed_class[seeded]
    return result


def trace_contours(free):
    rows, cols = free.shape

    def is_wall(x, y):
        if x < 0 or x >= rows or y < 0 or y >= cols:
            return True
        return not free[x, y]

    visited = set()
    contours = []
    edge_candidates = np.argwhere(free)
    for cell_x, cell_y in edge_candidates:
        for side in range(4):
            wall_x, wall_y = cell_x + SIDE_VECTORS[side][0], cell_y + SIDE_VECTORS[side][1]
            if not is_wall(wall_x, wall_y):
                continue
            start = (int(cell_x), int(cell_y), side)
            if start in visited:
                continue
            loop = []
            edge = start
            while True:
                loop.append(edge)
                visited.add(edge)
                x, y, s = edge
                motion = (s + 1) % 4
                move_x, move_y = SIDE_VECTORS[motion]
                ahead = (x + move_x, y + move_y)
                diag = (x + move_x + SIDE_VECTORS[s][0], y + move_y + SIDE_VECTORS[s][1])
                if is_wall(*ahead):
                    edge = (x, y, motion)
                elif is_wall(*diag):
                    edge = (ahead[0], ahead[1], s)
                else:
                    edge = (diag[0], diag[1], (s + 3) % 4)
                if edge == start:
                    break
            contours.append(loop)
    return contours


def smooth_contour_families(loop, window, tie_band, tie_ratio):
    length = len(loop)
    normal_x = np.array([-SIDE_VECTORS[s][0] for _, _, s in loop], dtype=np.int64)
    normal_y = np.array([-SIDE_VECTORS[s][1] for _, _, s in loop], dtype=np.int64)
    half_window = min(window, (length - 1) // 2)
    kernel = 2 * half_window + 1
    extended_x = np.concatenate([normal_x[-half_window:], normal_x, normal_x[:half_window]]) \
        if half_window > 0 else normal_x
    extended_y = np.concatenate([normal_y[-half_window:], normal_y, normal_y[:half_window]]) \
        if half_window > 0 else normal_y
    cumulative_x = np.concatenate([[0], np.cumsum(extended_x)])
    cumulative_y = np.concatenate([[0], np.cumsum(extended_y)])
    sum_x = cumulative_x[kernel:] - cumulative_x[:-kernel]
    sum_y = cumulative_y[kernel:] - cumulative_y[:-kernel]

    diagonal_score = sum_x + sum_y
    tie_threshold = np.maximum(tie_band, tie_ratio * (np.abs(sum_x) + np.abs(sum_y)))
    families = np.zeros(length, dtype=np.int8)
    families[diagonal_score > tie_threshold] = BLUE_FAMILY
    families[diagonal_score < -tie_threshold] = ORANGE_FAMILY
    return families, sum_x, sum_y


def fill_tie_runs(loop, families, handicaps, handicap_cap=HANDICAP_CAP):
    length = len(families)
    if not families.any():
        raw_side = loop[0][2]
        families[:] = BLUE_FAMILY if raw_side in (SIDE_N, SIDE_W) else ORANGE_FAMILY
        return families
    undecided = families == 0
    if not undecided.any():
        return families
    run_starts = [int(i) for i in np.flatnonzero(undecided)
                  if not undecided[(i - 1) % length]]
    for start in run_starts:
        end = start
        while undecided[end % length]:
            end += 1
        left_family = families[(start - 1) % length]
        right_family = families[end % length]
        run_length = end - start
        weight_left = handicap_cap + 1 - int(handicaps[(start - 1) % length])
        weight_right = handicap_cap + 1 - int(handicaps[end % length])
        left_count = round(run_length * weight_left / (weight_left + weight_right))
        split = start + left_count
        while split < end and loop[split % length][:2] == loop[(split - 1) % length][:2]:
            split += 1
        for position in range(start, split):
            families[position % length] = left_family
        for position in range(split, end):
            families[position % length] = right_family
    return families


def contour_span_profile(loop, sum_x, sum_y, h_span, v_span):
    normal_spans = np.empty(len(loop), dtype=np.int32)
    perpendicular_spans = np.empty(len(loop), dtype=np.int32)
    for index, (x, y, _) in enumerate(loop):
        if abs(sum_x[index]) >= abs(sum_y[index]):
            normal_spans[index] = v_span[x, y]
            perpendicular_spans[index] = h_span[x, y]
        else:
            normal_spans[index] = h_span[x, y]
            perpendicular_spans[index] = v_span[x, y]
    return normal_spans, perpendicular_spans


def absorb_short_arcs(families, min_arc=5):
    length = len(families)
    switches = [i for i in range(length) if families[i] != families[i - 1]]
    if len(switches) < 2:
        return families, 0
    absorbed = 0
    result = families.copy()
    for start, end in zip(switches, switches[1:] + [switches[0] + length]):
        if end - start < min_arc:
            for k in range(start, end):
                result[k % length] = -families[start % length]
            absorbed += 1
    return result, absorbed


def contour_classes(families, sum_x, sum_y):
    classes = np.zeros(len(families), dtype=np.uint8)
    blue = families == BLUE_FAMILY
    classes[blue & (sum_x >= sum_y)] = H_NORTH
    classes[blue & (sum_x < sum_y)] = V_WEST
    orange = ~blue
    classes[orange & (sum_x <= sum_y)] = H_SOUTH
    classes[orange & (sum_x > sum_y)] = V_EAST
    return classes


OPPOSITE_LIMIT = 40


def enforce_opposition(free, loops_data):
    rows, cols = free.shape
    col_index = np.broadcast_to(np.arange(cols)[None, :], free.shape)
    row_index = np.broadcast_to(np.arange(rows)[:, None], free.shape)
    last_wall_west = np.maximum.accumulate(np.where(free, -1, col_index), axis=1)
    next_wall_east = np.minimum.accumulate(
        np.where(free, cols, col_index)[:, ::-1], axis=1)[:, ::-1]
    last_wall_north = np.maximum.accumulate(np.where(free, -1, row_index), axis=0)
    next_wall_south = np.minimum.accumulate(
        np.where(free, rows, row_index)[::-1, :], axis=0)[::-1, :]

    arc_id_grid = np.full(free.shape, -1, dtype=np.int32)
    arc_family = []
    arc_length = []
    arc_span = []
    arc_owner = []
    edge_arcs = []
    for data_index, (loop, families, sum_x, sum_y, normal_spans, handicaps) in enumerate(
            loops_data):
        length = len(loop)
        edge_arc = np.empty(length, dtype=np.int32)
        switches = [i for i in range(length) if families[i] != families[i - 1]]
        if not switches:
            arcs = [(0, length)]
        else:
            arcs = list(zip(switches, switches[1:] + [switches[0] + length]))
        for start, end in arcs:
            arc_id = len(arc_family)
            arc_family.append(int(families[start % length]))
            arc_length.append(end - start)
            arc_span.append((start, end))
            arc_owner.append(data_index)
            for k in range(start, end):
                position = k % length
                edge_arc[position] = arc_id
                cell_x, cell_y, _ = loop[position]
                arc_id_grid[cell_x, cell_y] = arc_id
        edge_arcs.append(edge_arc)

    votes_same = np.zeros(len(arc_family), dtype=np.int64)
    votes_diff = np.zeros(len(arc_family), dtype=np.int64)
    strongest_opponent = np.zeros(len(arc_family), dtype=np.int64)
    for (loop, families, sum_x, sum_y, normal_spans, handicaps), edge_arc in zip(
            loops_data, edge_arcs):
        for k, (x, y, _) in enumerate(loop):
            if normal_spans[k] > OPPOSITE_LIMIT:
                continue
            if abs(sum_x[k]) >= abs(sum_y[k]):
                if sum_x[k] > 0:
                    ox, oy = next_wall_south[x, y] - 1, y
                elif sum_x[k] < 0:
                    ox, oy = last_wall_north[x, y] + 1, y
                else:
                    continue
            else:
                if sum_y[k] > 0:
                    ox, oy = x, next_wall_east[x, y] - 1
                elif sum_y[k] < 0:
                    ox, oy = x, last_wall_west[x, y] + 1
                else:
                    continue
            opponent = arc_id_grid[ox, oy]
            own = edge_arc[k]
            if opponent < 0 or opponent == own:
                continue
            if arc_family[opponent] == arc_family[own]:
                votes_same[own] += 1
                strongest_opponent[own] = max(strongest_opponent[own], arc_length[opponent])
            else:
                votes_diff[own] += 1

    flipped = 0
    for arc_id, (start, end) in enumerate(arc_span):
        if (votes_same[arc_id] > votes_diff[arc_id]
                and votes_same[arc_id] >= 3
                and arc_length[arc_id] < strongest_opponent[arc_id]):
            loop, families = loops_data[arc_owner[arc_id]][:2]
            length = len(loop)
            for k in range(start, end):
                families[k % length] = -arc_family[arc_id]
            flipped += 1
    return flipped


def contour_seed_classes(free, window, tie_band, tie_ratio):
    contours = trace_contours(free)
    h_span, v_span = straight_spans(free)

    loops_data = []
    for loop in contours:
        families, sum_x, sum_y = smooth_contour_families(loop, window, tie_band, tie_ratio)
        normal_spans, perpendicular_spans = contour_span_profile(loop, sum_x, sum_y,
                                                                 h_span, v_span)
        handicaps = np.minimum(HANDICAP_CAP, np.maximum(0, normal_spans - perpendicular_spans))
        end_edges = normal_spans > np.maximum(END_OPEN_SPAN, 2 * perpendicular_spans)
        families[end_edges] = 0
        families = fill_tie_runs(loop, families, handicaps)
        families, _ = absorb_short_arcs(families)
        loops_data.append((loop, families, sum_x, sum_y, normal_spans, handicaps))

    for _ in range(2):
        if enforce_opposition(free, loops_data) == 0:
            break

    seed_class = np.full(free.shape, WALL, dtype=np.uint8)
    seed_start = np.full(free.shape, UNREACHED, dtype=np.int32)
    side_priority = {SIDE_N: 0, SIDE_W: 1, SIDE_S: 2, SIDE_E: 3}
    best_priority = np.full(free.shape, 9, dtype=np.uint8)
    for loop, families, sum_x, sum_y, normal_spans, handicaps in loops_data:
        loop_classes = contour_classes(families, sum_x, sum_y)
        for index, ((cell_x, cell_y, side), class_id) in enumerate(zip(loop, loop_classes)):
            priority = side_priority[side]
            if priority < best_priority[cell_x, cell_y]:
                best_priority[cell_x, cell_y] = priority
                seed_class[cell_x, cell_y] = class_id
                seed_start[cell_x, cell_y] = handicaps[index]
    return seed_class, seed_start, len(contours)


def widen_pinched_lanes(free, classes, passes=2):
    widened = 0
    for _ in range(passes):
        pinched = detect_pinched_lanes(free, classes)
        if not pinched.any():
            break
        family_blue = (classes == H_NORTH) | (classes == V_WEST)
        for shift_x, shift_y in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
            wall_ahead = ~shifted(free, -shift_x, -shift_y)
            opposite_free = shifted(free, shift_x, shift_y)
            opposite_blue = shifted(family_blue, shift_x, shift_y)
            source = pinched & wall_ahead & opposite_free & (opposite_blue != family_blue)
            if not source.any():
                continue
            target = shifted(source, -shift_x, -shift_y) & free
            source_class = shifted_values(classes, -shift_x, -shift_y, WALL)
            changed = target & (source_class != WALL) & (classes != source_class)
            classes[changed] = source_class[changed]
            widened += int(changed.sum())
    return widened


def shifted_values(values, shift_x, shift_y, fill):
    result = np.full_like(values, fill)
    source_x = slice(max(0, -shift_x), values.shape[0] - max(0, shift_x))
    target_x = slice(max(0, shift_x), values.shape[0] - max(0, -shift_x))
    source_y = slice(max(0, -shift_y), values.shape[1] - max(0, shift_y))
    target_y = slice(max(0, shift_y), values.shape[1] - max(0, -shift_y))
    result[target_x, target_y] = values[source_x, source_y]
    return result


def classify_lanes(free, window, tie_band, tie_ratio):
    seed_class, seed_start, contour_count = contour_seed_classes(free, window, tie_band, tie_ratio)
    classes = wave_classes(free, seed_class, seed_start)
    widened = widen_pinched_lanes(free, classes)
    return classes, contour_count, widened


def straight_spans(free):
    rows, cols = free.shape
    col_index = np.broadcast_to(np.arange(cols)[None, :], free.shape)
    row_index = np.broadcast_to(np.arange(rows)[:, None], free.shape)
    last_wall_west = np.maximum.accumulate(np.where(free, -1, col_index), axis=1)
    next_wall_east = np.minimum.accumulate(
        np.where(free, cols, col_index)[:, ::-1], axis=1)[:, ::-1]
    last_wall_north = np.maximum.accumulate(np.where(free, -1, row_index), axis=0)
    next_wall_south = np.minimum.accumulate(
        np.where(free, rows, row_index)[::-1, :], axis=0)[::-1, :]
    h_span = next_wall_east - last_wall_west - 1
    v_span = next_wall_south - last_wall_north - 1
    return h_span, v_span


def detect_pinched_lanes(free, classes):
    family_blue = (classes == H_NORTH) | (classes == V_WEST)
    h_span, v_span = straight_spans(free)
    pinched = np.zeros(free.shape, dtype=bool)
    for (shift_x, shift_y), span in [((-1, 0), v_span), ((1, 0), v_span),
                                     ((0, -1), h_span), ((0, 1), h_span)]:
        wall_ahead = ~shifted(free, -shift_x, -shift_y)
        opposite_free = shifted(free, shift_x, shift_y)
        opposite_blue = shifted(family_blue, shift_x, shift_y)
        family_differs = opposite_free & (opposite_blue != family_blue)
        pinched |= free & wall_ahead & family_differs & (span >= 4)
    return pinched


def dump_flow(classes, out_path):
    lookup = np.array(FLOW_CHARS)
    lines = ["".join(row) for row in lookup[classes]]
    with open(out_path, "w") as handle:
        handle.write(f"{classes.shape[0]} {classes.shape[1]}\n")
        handle.write("\n".join(lines) + "\n")


def plot_global(classes, title, out_path, scale=1):
    cmap = ListedColormap(CLASS_COLORS)
    rows, cols = classes.shape
    fig, axis = plt.subplots(figsize=(cols / 100 * scale, rows / 100 * scale), dpi=100)
    axis.imshow(classes, cmap=cmap, vmin=0, vmax=len(CLASS_COLORS) - 1,
                interpolation="nearest")
    axis.set_title(title, fontsize=10)
    axis.axis("off")
    fig.tight_layout(pad=0.2)
    fig.savefig(out_path)
    plt.close(fig)


def plot_zoom(classes, x0, y0, size_x, size_y, out_path, title):
    fragment = classes[x0:x0 + size_x, y0:y0 + size_y]
    cmap = ListedColormap(CLASS_COLORS)
    fig, axis = plt.subplots(figsize=(size_y / 6, size_x / 6), dpi=100)
    axis.imshow(fragment, cmap=cmap, vmin=0, vmax=len(CLASS_COLORS) - 1,
                interpolation="nearest")
    axis.set_title(title, fontsize=11)
    axis.set_xticks([])
    axis.set_yticks([])
    fig.tight_layout(pad=0.2)
    fig.savefig(out_path)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", default="example_problems/game.domain/maps/orz900d.map")
    parser.add_argument("--out", default=None, help="default: gg_viz/<map-basename>_lanes2")
    parser.add_argument("--zoom", action="append", default=[],
                        help="фрагмент x0,y0,size_x,size_y (можно несколько)")
    parser.add_argument("--contour-window", type=int, default=12,
                        help="полуокно сглаживания нормали вдоль контура стены")
    parser.add_argument("--tie-band", type=int, default=3,
                        help="|nx+ny| <= band около диагонали наследует цвет по непрерывности")
    parser.add_argument("--tie-ratio", type=float, default=0.4,
                        help="|nx+ny| <= ratio*(|nx|+|ny|) — угловая зона диагонали (наследование)")
    args = parser.parse_args()

    map_base = os.path.splitext(os.path.basename(args.map))[0]
    out_dir = args.out or os.path.join("gg_viz", f"{map_base}_lanes2")
    os.makedirs(out_dir, exist_ok=True)

    free = load_map(args.map)
    rows, cols = free.shape
    classes, contour_count, widened = classify_lanes(free, args.contour_window,
                                                     args.tie_band, args.tie_ratio)

    total_free = int(free.sum())
    print(f"map {map_base} {rows}x{cols}, free={total_free}, контуров стен: {contour_count}, "
          f"расширено зажатых полос: {widened} кл.")
    counts = collections.Counter(classes[free].tolist())
    blue_total = counts.get(H_NORTH, 0) + counts.get(V_WEST, 0)
    orange_total = counts.get(H_SOUTH, 0) + counts.get(V_EAST, 0)
    print("стороны:")
    for class_id, count in sorted(counts.items()):
        print(f"  {CLASS_NAMES[class_id]:8s} {count:7d} ({100.0 * count / total_free:5.1f}%)")
    print(f"полосы: синяя {blue_total} ({100.0 * blue_total / total_free:.1f}%), "
          f"оранжевая {orange_total} ({100.0 * orange_total / total_free:.1f}%)")

    pinched = detect_pinched_lanes(free, classes)
    pinched_count = int(pinched.sum())
    if pinched_count > 0:
        cells = {tuple(cell) for cell in np.argwhere(pinched)}
        groups = []
        remaining = set(cells)
        while remaining:
            queue = [remaining.pop()]
            group = [queue[0]]
            while queue:
                cell_x, cell_y = queue.pop()
                for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                    neighbor = (cell_x + dx, cell_y + dy)
                    if neighbor in remaining:
                        remaining.remove(neighbor)
                        group.append(neighbor)
                        queue.append(neighbor)
            groups.append(group)
        large_groups = sorted((g for g in groups if len(g) >= 3), key=len, reverse=True)
        sample = ", ".join(f"({g[0][0]},{g[0][1]})x{len(g)}" for g in large_groups[:10])
        print(f"детектор зажатых полос: {pinched_count} клеток в {len(groups)} группах; "
              f"корни переключений (<3 кл.): {len(groups) - len(large_groups)}, "
              f"крупные: {len(large_groups)}" + (f" — {sample}" if large_groups else ""))
    else:
        print("детектор зажатых полос: 0 клеток")

    flow_path = os.path.join(out_dir, f"{map_base}_sides.flow")
    dump_flow(classes, flow_path)
    print(f"flow: {flow_path}")

    plot_global(classes, f"Стадия 1: полоса движения ({map_base})",
                os.path.join(out_dir, "stage1_sides_global.png"))
    zooms = args.zoom or ["330,700,60,90", "560,900,70,100", "505,970,70,60"]
    for index, zoom in enumerate(zooms):
        x0, y0, size_x, size_y = (int(v) for v in zoom.split(","))
        plot_zoom(classes, x0, y0, size_x, size_y,
                  os.path.join(out_dir, f"stage1_sides_zoom{index}.png"),
                  f"Полосы, фрагмент ({x0},{y0})+{size_x}x{size_y}")
    print(f"готово: PNG в {out_dir}/")


if __name__ == "__main__":
    main()
