#!/usr/bin/env python3
"""Прототип программного lane-GG: двухполосное движение по «венам» карты.

Правило — единая сторона движения (правостороннее): агент держит ближайшую
стену справа. Тогда на горизонтальной дороге верхняя полоса (стена сверху)
течёт на запад, нижняя — на восток; в повороте полосы одного цвета перетекают
сами в себя (внешняя/внутренняя дуга) без пересечения. Работает и на
коридорных картах (orz900d), и на открытых с застройкой (bos): на открытых
полосы обнимают периметры зданий, глубокое открытое — нейтрально.

Семейство вариантов для свипов (лобовых встреч нет ни в одном по построению):
  --chirality right|left|random — направление обхода препятствий; random даёт
      КАЖДОМУ зданию (wall-компоненте) свою хиральность от --seed/--flip-prob:
      улица между зданиями разной хиральности эмерджентно становится
      односторонней, каждый сид — другая картина потоков.
  --median-neutral — нейтрализовать осевую линию улиц (клетки, где соседние
      полосы смотрят на противоположные стены) вместо произвольной стороны.
  --narrow-mode twolane|oneway, --narrow-span, --narrow-against, --narrow-dir
      snake|random — узкие проходы: двухполосно или целиком в одну сторону
      (направление — snake по чётности или случайное от seed); against=0 —
      полный блок ('x' в дампе) с directed-проверкой связности.
  --open-radius — глубина полос от стены (дальше — открытая зона).
  --open-mode neutral|voronoi|snake|vortex — что делать с открытыми зонами:
      нейтраль | дотянуть полосы до упора (Voronoi-обтекание ближайшего
      препятствия) | snake-чередование рядов | K случайных вихрей от seed
      (--vortex-count) — плавная крупномасштабная циркуляция.
  --w-along/--w-cross/--w-against/--w-neutral — веса FW по типу движения
      относительно потока (по / поперёк / против / вне полос), 0 = блок;
      --w-rotate/--w-wait — веса поворотов и ожидания; --align-threshold —
      граница «поперёк»/«против» по dot. --narrow-against по умолчанию
      наследует --w-against.

Стадии (все визуализируются в PNG):
  1. ЦВЕТ полосы = с какой стороны ближайшая стена (wall-N/S/E/W) +
     спец-классы: narrow (шир. 1), narrow-oneway, open, median.
  2. НАПРАВЛЕНИЕ = вектор к стене, повёрнутый на 90° с учётом хиральности.
  3. ВЕСА per (cell, dir): по типам движения (along/cross/against/neutral +
     rotate/wait). Палитра малая (uint16-HM): дефолт 1/1/8/1.

Выход: gg_viz/<map>_lanes/{stage1_colors,stage2_dirs,stage3_weights}*<tag>.png,
дамп GG в формате LORR_LOAD_GG (маркер "GG") и статистика классов в stdout.
"""

import argparse
import collections
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

EAST, SOUTH, WEST, NORTH = 0, 1, 2, 3
DIR_VECTORS = [(0, 1), (1, 0), (0, -1), (-1, 0)]
DIR_NAMES = ["E", "S", "W", "N"]

(WALL, LANE_WALL_N, LANE_WALL_S, LANE_WALL_E, LANE_WALL_W,
 NARROW, OPEN, NARROW_ONEWAY, MEDIAN) = range(9)
CLASS_NAMES = ["wall", "wall-N", "wall-S", "wall-E", "wall-W",
               "narrow", "open", "narrow-1way", "median"]

OK_WEIGHT = 1
PENALTY_WEIGHT = 8
BLOCKED = 0
ALIGN_THRESHOLD = 0.3
MEDIAN_OPPOSITE_DOT = -0.2


FLOW_CHARS = {EAST: ">", SOUTH: "v", WEST: "<", NORTH: "^"}
FLOW_DIRS = {">": EAST, "v": SOUTH, "<": WEST, "^": NORTH}


def write_flow_field(path, free, flow_x, flow_y):
    """Компактный .flow для ручного редактирования (scripts/gg_editor.html):
    '#'=стена, '.'=нейтраль, >v<^ = направление клетки."""
    rows, cols = free.shape
    snapped = snapped_direction(flow_x, flow_y)
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    with open(path, "w") as handle:
        handle.write(f"{rows} {cols}\n")
        for x in range(rows):
            row_chars = []
            for y in range(cols):
                if not free[x, y]:
                    row_chars.append("#")
                elif not directed[x, y]:
                    row_chars.append(".")
                else:
                    row_chars.append(FLOW_CHARS[int(snapped[x, y])])
            handle.write("".join(row_chars) + "\n")


def read_flow_field(path, free):
    """Чтение .flow (после ручной правки). Размеры обязаны совпасть с картой;
    стены из карты — источник истины ('#' в .flow игнорируется в пользу карты)."""
    rows, cols = free.shape
    with open(path) as handle:
        header = handle.readline().split()
        file_rows, file_cols = int(header[0]), int(header[1])
        if (file_rows, file_cols) != (rows, cols):
            raise ValueError(f".flow {file_rows}x{file_cols} не совпадает с картой {rows}x{cols}")
        flow_x = np.zeros((rows, cols))
        flow_y = np.zeros((rows, cols))
        for x in range(rows):
            line = handle.readline().rstrip("\n")
            for y, ch in enumerate(line[:cols]):
                if ch in FLOW_DIRS and free[x, y]:
                    dx, dy = DIR_VECTORS[FLOW_DIRS[ch]]
                    flow_x[x, y] = dx
                    flow_y[x, y] = dy
    return flow_x, flow_y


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


def nearest_wall_transform(free):
    """Dead-reckoning feature transform: для каждой клетки координаты ближайшей
    стены (euclidean, 8-соседей в развёртке). Границы карты считаются стеной.
    Возвращает также координаты источника в padded-сетке — для привязки клетки
    к wall-компоненте (хиральность)."""
    rows, cols = free.shape
    padded_wall = np.ones((rows + 2, cols + 2), dtype=bool)
    padded_wall[1:-1, 1:-1] = ~free

    dist2 = np.where(padded_wall, 0.0, np.inf)
    src_x, src_y = np.meshgrid(np.arange(rows + 2), np.arange(cols + 2), indexing="ij")
    src_x = np.where(padded_wall, src_x, -1)
    src_y = np.where(padded_wall, src_y, -1)

    d2 = dist2.tolist()
    sx = src_x.tolist()
    sy = src_y.tolist()

    def relax(x, y, nx, ny):
        if sx[nx][ny] < 0:
            return
        cand = (x - sx[nx][ny]) ** 2 + (y - sy[nx][ny]) ** 2
        if cand < d2[x][y]:
            d2[x][y] = cand
            sx[x][y] = sx[nx][ny]
            sy[x][y] = sy[nx][ny]

    height, width = rows + 2, cols + 2
    for x in range(1, height - 1):
        for y in range(1, width - 1):
            if d2[x][y] == 0.0:
                continue
            relax(x, y, x - 1, y - 1)
            relax(x, y, x - 1, y)
            relax(x, y, x - 1, y + 1)
            relax(x, y, x, y - 1)
    for x in range(height - 2, 0, -1):
        for y in range(width - 2, 0, -1):
            if d2[x][y] == 0.0:
                continue
            relax(x, y, x + 1, y + 1)
            relax(x, y, x + 1, y)
            relax(x, y, x + 1, y - 1)
            relax(x, y, x, y + 1)

    dist = np.sqrt(np.asarray(d2, dtype=np.float64))[1:-1, 1:-1]
    src_x = np.asarray(sx, dtype=np.int32)[1:-1, 1:-1]
    src_y = np.asarray(sy, dtype=np.int32)[1:-1, 1:-1]
    wall_dx = src_x.astype(np.float64) - np.arange(1, rows + 1)[:, None]
    wall_dy = src_y.astype(np.float64) - np.arange(1, cols + 1)[None, :]
    return dist, wall_dx, wall_dy, src_x, src_y


def wall_components(free):
    """8-связные компоненты стен в padded-сетке (внешняя рамка карты — тоже
    стена; здания, касающиеся края, сливаются с рамкой)."""
    rows, cols = free.shape
    padded_wall = np.ones((rows + 2, cols + 2), dtype=bool)
    padded_wall[1:-1, 1:-1] = ~free
    labels = np.full(padded_wall.shape, -1, dtype=np.int32)
    count = 0
    height, width = padded_wall.shape
    for x in range(height):
        for y in range(width):
            if not padded_wall[x, y] or labels[x, y] >= 0:
                continue
            stack = [(x, y)]
            labels[x, y] = count
            while stack:
                cx, cy = stack.pop()
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        nx, ny = cx + dx, cy + dy
                        if 0 <= nx < height and 0 <= ny < width and padded_wall[nx, ny] and labels[nx, ny] < 0:
                            labels[nx, ny] = count
                            stack.append((nx, ny))
            count += 1
    return labels, count


def component_chirality(count, mode, seed, flip_prob):
    """+1 = правостороннее (стена справа), -1 = левостороннее, на компоненту."""
    if mode == "right":
        return np.ones(count, dtype=np.int8)
    if mode == "left":
        return -np.ones(count, dtype=np.int8)
    rng = np.random.default_rng(seed)
    flips = rng.random(count) < flip_prob
    return np.where(flips, -1, 1).astype(np.int8)


def span_widths(free):
    """h_span/v_span: длина непрерывного свободного отрезка через клетку по
    горизонтали и вертикали. min(h, v) ~ ширина прохода."""
    rows, cols = free.shape
    h_span = np.zeros((rows, cols), dtype=np.int32)
    v_span = np.zeros((rows, cols), dtype=np.int32)
    for x in range(rows):
        y = 0
        while y < cols:
            if not free[x, y]:
                y += 1
                continue
            y2 = y
            while y2 < cols and free[x, y2]:
                y2 += 1
            h_span[x, y:y2] = y2 - y
            y = y2
    for y in range(cols):
        x = 0
        while x < rows:
            if not free[x, y]:
                x += 1
                continue
            x2 = x
            while x2 < rows and free[x2, y]:
                x2 += 1
            v_span[x:x2, y] = x2 - x
            x = x2
    return h_span, v_span


def detect_narrow_passages(free, h_span, v_span, span_limit, direction_mode, seed):
    """Компоненты узких проходов (min-span <= limit) + направление на компоненту:
    ось — по большему суммарному спану; знак — snake по чётности bbox
    min-координаты поперёк оси либо случайный (--narrow-dir random)."""
    rows, cols = free.shape
    narrow_mask = free & (np.minimum(h_span, v_span) <= span_limit)
    component = np.full((rows, cols), -1, dtype=np.int32)
    directions = []
    rng = np.random.default_rng(seed + 1)
    for x in range(rows):
        for y in range(cols):
            if not narrow_mask[x, y] or component[x, y] >= 0:
                continue
            comp_id = len(directions)
            stack = [(x, y)]
            component[x, y] = comp_id
            cells = []
            while stack:
                cx, cy = stack.pop()
                cells.append((cx, cy))
                for dx, dy in DIR_VECTORS:
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < rows and 0 <= ny < cols and narrow_mask[nx, ny] and component[nx, ny] < 0:
                        component[nx, ny] = comp_id
                        stack.append((nx, ny))
            h_total = sum(h_span[c] for c in cells)
            v_total = sum(v_span[c] for c in cells)
            horizontal = h_total >= v_total
            if direction_mode == "random":
                positive = bool(rng.integers(0, 2))
            elif horizontal:
                positive = (min(c[0] for c in cells) & 1) == 0
            else:
                positive = (min(c[1] for c in cells) & 1) == 0
            if horizontal:
                direction = EAST if positive else WEST
            else:
                direction = SOUTH if positive else NORTH
            directions.append(direction)
    return component, directions


def classify(free, dist, wall_dx, wall_dy, open_radius, narrow_component):
    rows, cols = free.shape
    wall = ~free
    padded = np.ones((rows + 2, cols + 2), dtype=bool)
    padded[1:-1, 1:-1] = wall
    wall_n = padded[:-2, 1:-1]
    wall_s = padded[2:, 1:-1]
    wall_w = padded[1:-1, :-2]
    wall_e = padded[1:-1, 2:]

    lane_class = np.full((rows, cols), WALL, dtype=np.uint8)
    narrow = free & ((wall_n & wall_s) | (wall_w & wall_e))
    open_area = free & ~narrow & (dist > open_radius)

    vertical_dominant = np.abs(wall_dx) >= np.abs(wall_dy)
    lane = np.where(
        vertical_dominant,
        np.where(wall_dx > 0, LANE_WALL_S, LANE_WALL_N),
        np.where(wall_dy > 0, LANE_WALL_E, LANE_WALL_W),
    ).astype(np.uint8)

    lane_class[free] = lane[free]
    lane_class[narrow] = NARROW
    lane_class[open_area] = OPEN
    lane_class[(narrow_component >= 0) & free] = NARROW_ONEWAY
    return lane_class


def mark_median(lane_class, wall_dx, wall_dy):
    """Осевая линия: направленная клетка, у которой есть направленный 4-сосед,
    смотрящий на противоположную стену (dot нормалей < MEDIAN_OPPOSITE_DOT)."""
    norm = np.hypot(wall_dx, wall_dy)
    norm[norm == 0] = 1.0
    ux, uy = wall_dx / norm, wall_dy / norm
    directed = (lane_class >= LANE_WALL_N) & (lane_class <= LANE_WALL_W)
    ridge = np.zeros(lane_class.shape, dtype=bool)
    for dx, dy in DIR_VECTORS:
        sh_ux = np.roll(ux, (-dx, -dy), axis=(0, 1))
        sh_uy = np.roll(uy, (-dx, -dy), axis=(0, 1))
        sh_dir = np.roll(directed, (-dx, -dy), axis=(0, 1))
        dot = ux * sh_ux + uy * sh_uy
        ridge |= directed & sh_dir & (dot < MEDIAN_OPPOSITE_DOT)
    lane_class[ridge] = MEDIAN
    return int(ridge.sum())


def open_flow_field(shape, open_mode, seed, vortex_count):
    """Поток для открытых зон: snake — чередование рядов E/W; vortex — сумма
    K случайных вихрей (тангенциальное поле 1/r^2, у каждого своя хиральность)."""
    rows, cols = shape
    if open_mode == "snake":
        flow_y = np.tile(np.where(np.arange(rows) % 2 == 0, 1.0, -1.0)[:, None], (1, cols))
        return np.zeros(shape), flow_y
    if open_mode == "vortex":
        rng = np.random.default_rng(seed + 7)
        center_x = rng.uniform(0, rows, vortex_count)
        center_y = rng.uniform(0, cols, vortex_count)
        chir = rng.choice([-1.0, 1.0], vortex_count)
        grid_x, grid_y = np.meshgrid(np.arange(rows, dtype=np.float64),
                                     np.arange(cols, dtype=np.float64), indexing="ij")
        flow_x = np.zeros(shape)
        flow_y = np.zeros(shape)
        for i in range(vortex_count):
            dx = grid_x - center_x[i]
            dy = grid_y - center_y[i]
            r2 = dx * dx + dy * dy + 25.0
            flow_x += chir[i] * (-dy) / r2
            flow_y += chir[i] * dx / r2
        norm = np.hypot(flow_x, flow_y)
        norm[norm == 0] = 1.0
        return flow_x / norm, flow_y / norm
    return None


def flow_vectors(lane_class, wall_dx, wall_dy, chirality_at_cell,
                 narrow_component, narrow_directions, open_field=None):
    """m = chirality * rot90(v_к_стене): (vx,vy) -> chir*(-vy,vx).
    Узкие oneway-проходы получают кардинальный поток своей компоненты,
    открытые зоны — поле open_field (snake/vortex), если задано."""
    norm = np.hypot(wall_dx, wall_dy)
    norm[norm == 0] = 1.0
    flow_x = chirality_at_cell * (-wall_dy) / norm
    flow_y = chirality_at_cell * wall_dx / norm
    directed = (lane_class >= LANE_WALL_N) & (lane_class <= LANE_WALL_W)
    flow_x = np.where(directed, flow_x, 0.0)
    flow_y = np.where(directed, flow_y, 0.0)
    if open_field is not None:
        open_cells = lane_class == OPEN
        flow_x[open_cells] = open_field[0][open_cells]
        flow_y[open_cells] = open_field[1][open_cells]
    oneway = lane_class == NARROW_ONEWAY
    if oneway.any():
        dir_x = np.array([dv[0] for dv in DIR_VECTORS], dtype=np.float64)
        dir_y = np.array([dv[1] for dv in DIR_VECTORS], dtype=np.float64)
        comp_dirs = np.array(narrow_directions, dtype=np.int32)
        cells = np.where(oneway)
        comp = narrow_component[cells]
        flow_x[cells] = dir_x[comp_dirs[comp]]
        flow_y[cells] = dir_y[comp_dirs[comp]]
    return flow_x, flow_y


def smooth_flow(flow_x, flow_y, free, radius):
    """Маскированное box-сглаживание поля потока: у поворотов дуги растягиваются
    на всю ширину коридора (шире веер, меньше воронка у внутреннего угла). Там,
    где сглаживание взаимогасит встречные полосы (|среднее| мало — осевая),
    оставляем исходный вектор, чтобы не плодить нейтральную осевую."""
    rows, cols = free.shape
    kernel = 2 * radius + 1
    free_f = free.astype(np.float64)

    def box_sum(arr):
        padded = np.zeros((rows + kernel - 1, cols + kernel - 1))
        padded[radius:radius + rows, radius:radius + cols] = arr
        csum = padded.cumsum(axis=0).cumsum(axis=1)
        csum = np.pad(csum, ((1, 0), (1, 0)))
        return (csum[kernel:, kernel:] - csum[:-kernel, kernel:]
                - csum[kernel:, :-kernel] + csum[:-kernel, :-kernel])

    count = box_sum(free_f)
    count[count == 0] = 1.0
    mean_x = box_sum(flow_x * free_f) / count
    mean_y = box_sum(flow_y * free_f) / count
    magnitude = np.hypot(mean_x, mean_y)
    keep_original = magnitude < 0.3
    magnitude[magnitude == 0] = 1.0
    smoothed_x = np.where(keep_original, flow_x, mean_x / magnitude)
    smoothed_y = np.where(keep_original, flow_y, mean_y / magnitude)
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    smoothed_x = np.where(directed & free, smoothed_x, flow_x)
    smoothed_y = np.where(directed & free, smoothed_y, flow_y)
    return smoothed_x, smoothed_y


def segment_offsets(free):
    """Для каждой free-клетки расстояния (в клетках) до концов её горизонтального
    и вертикального свободных отрезков: west/east и north/south."""
    rows, cols = free.shape
    west_off = np.zeros((rows, cols), dtype=np.int32)
    east_off = np.zeros((rows, cols), dtype=np.int32)
    north_off = np.zeros((rows, cols), dtype=np.int32)
    south_off = np.zeros((rows, cols), dtype=np.int32)
    for x in range(rows):
        y = 0
        while y < cols:
            if not free[x, y]:
                y += 1
                continue
            y2 = y
            while y2 < cols and free[x, y2]:
                y2 += 1
            for yy in range(y, y2):
                west_off[x, yy] = yy - y
                east_off[x, yy] = y2 - 1 - yy
            y = y2
    for y in range(cols):
        x = 0
        while x < rows:
            if not free[x, y]:
                x += 1
                continue
            x2 = x
            while x2 < rows and free[x2, y]:
                x2 += 1
            for xx in range(x, x2):
                north_off[xx, y] = xx - x
                south_off[xx, y] = x2 - 1 - xx
            x = x2
    return west_off, east_off, north_off, south_off


def corridor_axis_flow(lane_class, free, h_span, v_span, chirality_at_cell,
                       flow_x, flow_y, axis_ratio):
    """Внутри однозначных коридоров поток задаёт ОСЬ прохода, а не ближайшая
    стена: бугры стен внутри коридора дают клетки с поперечным потоком —
    двусторонние швы в hard-режиме. Вертикальный коридор (v_span >=
    ratio*h_span): западная половина сечения → юг, восточная → север (правая
    хиральность; левая зеркально); горизонтальный — северная половина → запад,
    южная → восток. Только направленные полосные клетки; развязки и плазы
    (оси сравнимы) не трогаются."""
    directed = (lane_class >= LANE_WALL_N) & (lane_class <= LANE_WALL_W)
    west_off, east_off, north_off, south_off = segment_offsets(free)
    chir = np.sign(chirality_at_cell)
    vertical = directed & (v_span >= axis_ratio * h_span)
    horizontal = directed & (h_span >= axis_ratio * v_span) & ~vertical
    west_half = west_off <= east_off
    vertical_flow = np.where(west_half, 1.0, -1.0) * chir
    flow_x[vertical] = vertical_flow[vertical]
    flow_y[vertical] = 0.0
    north_half = north_off <= south_off
    horizontal_flow = np.where(north_half, -1.0, 1.0) * chir
    flow_y[horizontal] = horizontal_flow[horizontal]
    flow_x[horizontal] = 0.0
    return int(vertical.sum()), int(horizontal.sum())


def snap_flow_to_cardinal(flow_x, flow_y):
    """Движение агентов — только по 4 соседям, поэтому поле потока обязано быть
    кардинальным: диагональный вектор размазывает «против» на два направления
    (двойной блок в hard-режиме) и «по» на два (двойная халява). Каждая
    направленная клетка снапится к ближайшему кардиналу → ровно 1 along /
    2 cross / 1 against."""
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    snapped = snapped_direction(flow_x, flow_y)
    dir_x = np.array([dv[0] for dv in DIR_VECTORS], dtype=np.float64)
    dir_y = np.array([dv[1] for dv in DIR_VECTORS], dtype=np.float64)
    out_x = np.where(directed, dir_x[snapped], 0.0)
    out_y = np.where(directed, dir_y[snapped], 0.0)
    return out_x, out_y


def redirect_head_on_feeders(flow_x, flow_y, free):
    """Клетка не должна указывать в клетку со ВСТРЕЧНЫМ потоком (агент по
    along-градиенту влетает в лоб чужой полосе). Такие клетки перенаправляются
    в совместимый перпендикуляр — предпочтительно в направление потока
    клетки-цели (раннее вливание в поворот). Итерируем до фикспойнта.
    Тотальный запрет лево-поворотных вливаний пробовался и ОСЦИЛЛИРУЕТ
    (131930 переписей, поперечные ленты) — легальность левого вливания зависит
    от локальной геометрии развязки, глобальным локальным правилом не решается.
    Возвращает число перенаправленных клеток."""
    rows, cols = free.shape
    redirected_total = 0
    for _ in range(32):
        directed = (flow_x != 0.0) | (flow_y != 0.0)
        snapped = snapped_direction(flow_x, flow_y)
        changed = 0
        for x, y in np.argwhere(directed):
            direction = int(snapped[x, y])
            dx, dy = DIR_VECTORS[direction]
            nx, ny = x + dx, y + dy
            if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny] or not directed[nx, ny]:
                continue
            if int(snapped[nx, ny]) != (direction + 2) % 4:
                continue
            best_candidate = None
            for candidate in ((direction + 1) % 4, (direction + 3) % 4):
                cdx, cdy = DIR_VECTORS[candidate]
                cx, cy = x + cdx, y + cdy
                if not (0 <= cx < rows and 0 <= cy < cols) or not free[cx, cy]:
                    continue
                target_opposes = directed[cx, cy] and int(snapped[cx, cy]) == (candidate + 2) % 4
                if target_opposes:
                    continue
                target_merges = directed[cx, cy] and int(snapped[cx, cy]) == candidate
                if target_merges:
                    best_candidate = candidate
                    break
                if best_candidate is None:
                    best_candidate = candidate
            if best_candidate is None:
                continue
            flow_x[x, y] = DIR_VECTORS[best_candidate][0]
            flow_y[x, y] = DIR_VECTORS[best_candidate][1]
            changed += 1
        redirected_total += changed
        if changed == 0:
            break
    return redirected_total


def smooth_perpendicular_rogues(flow_x, flow_y, free):
    """Две локальные патологии полосного поля (паттерн юзера «v< / >>»):
      1) рогатая клетка — поток перпендикулярен ОБОИМ соседям их общей ленты
         (S-клетка посреди W-ленты): рвёт непрерывность полосы;
      2) cross-dump — перпендикулярная клетка, чей along сливает поток во
         ВСТРЕЧНУЮ ленту относительно её соседа по оси (v рядом с <, слив в >):
         пересечение встречных потоков.
    Обе вливаются в поток своей/ближней ленты. Итерируем до фикспойнта.
    Возвращает число исправленных клеток."""
    rows, cols = free.shape
    fixed_total = 0
    for _ in range(16):
        directed = (flow_x != 0.0) | (flow_y != 0.0)
        snapped = snapped_direction(flow_x, flow_y)
        fixed = 0
        for x, y in np.argwhere(directed):
            direction = int(snapped[x, y])
            dx, dy = DIR_VECTORS[direction]
            if direction in (EAST, WEST):
                neighbor_a, neighbor_b = (x - 1, y), (x + 1, y)
            else:
                neighbor_a, neighbor_b = (x, y - 1), (x, y + 1)
            lane_direction = None
            ax, ay = neighbor_a
            bx, by = neighbor_b
            both_valid = (0 <= ax < rows and 0 <= ay < cols and 0 <= bx < rows and 0 <= by < cols
                          and free[ax, ay] and free[bx, by] and directed[ax, ay] and directed[bx, by])
            if both_valid and int(snapped[ax, ay]) == int(snapped[bx, by]) \
                    and int(snapped[ax, ay]) % 2 != direction % 2:
                lane_direction = int(snapped[ax, ay])
            if lane_direction is None:
                nx, ny = x + dx, y + dy
                if 0 <= nx < rows and 0 <= ny < cols and free[nx, ny] and directed[nx, ny]:
                    target_direction = int(snapped[nx, ny])
                    if target_direction % 2 != direction % 2:
                        for sx, sy in (neighbor_a, neighbor_b):
                            if (0 <= sx < rows and 0 <= sy < cols and free[sx, sy]
                                    and directed[sx, sy]
                                    and int(snapped[sx, sy]) == (target_direction + 2) % 4):
                                lane_direction = (target_direction + 2) % 4
                                break
            if lane_direction is None:
                continue
            flow_x[x, y] = DIR_VECTORS[lane_direction][0]
            flow_y[x, y] = DIR_VECTORS[lane_direction][1]
            fixed += 1
        fixed_total += fixed
        if fixed == 0:
            break
    return fixed_total


def _candidate_legal_and_score(flow_x, flow_y, free, x, y, candidate, snapped, directed,
                               allow_rogue=False):
    """Легален ли кардинал candidate для клетки (x,y) и его согласие с соседями:
    не в стену, не лоб встречному, не рогатость посреди чужой ленты, не
    cross-dump во встречную пару. None = нелегален, иначе счёт согласия 0-4."""
    rows, cols = free.shape
    dx, dy = DIR_VECTORS[candidate]
    nx, ny = x + dx, y + dy
    if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]:
        return None
    left_feed_penalty_score = 0
    if directed[nx, ny]:
        if int(snapped[nx, ny]) == (candidate + 2) % 4:
            return None
        if int(snapped[nx, ny]) == (candidate + 3) % 4:
            left_feed_penalty_score = 2
    if candidate in (EAST, WEST):
        axis_neighbors = ((x - 1, y), (x + 1, y))
    else:
        axis_neighbors = ((x, y - 1), (x, y + 1))
    lane_flows = []
    for ax, ay in axis_neighbors:
        if 0 <= ax < rows and 0 <= ay < cols and free[ax, ay] and directed[ax, ay]:
            lane_flows.append(int(snapped[ax, ay]))
        else:
            lane_flows.append(None)
    if (not allow_rogue and lane_flows[0] is not None and lane_flows[0] == lane_flows[1]
            and lane_flows[0] % 2 != candidate % 2):
        return None
    if directed[nx, ny]:
        target_direction = int(snapped[nx, ny])
        if target_direction % 2 != candidate % 2:
            for lane_flow in lane_flows:
                if lane_flow is not None and lane_flow == (target_direction + 2) % 4:
                    return None
    for incoming_direction, (idx, idy) in enumerate(DIR_VECTORS):
        px, py = x - idx, y - idy
        if (0 <= px < rows and 0 <= py < cols and free[px, py] and directed[px, py]
                and int(snapped[px, py]) == incoming_direction
                and incoming_direction == (candidate + 2) % 4):
            return None
    score = 0
    for ndx, ndy in DIR_VECTORS:
        mx, my = x + ndx, y + ndy
        if (0 <= mx < rows and 0 <= my < cols and free[mx, my] and directed[mx, my]
                and int(snapped[mx, my]) == candidate):
            score += 2
    return max(0, score - left_feed_penalty_score)


def repaint_violation_cells(flow_x, flow_y, free):
    """Правильная покраска нарушителей (директива юзера: не лишать директивы,
    а красить верно). Каждой клетке с нарушением подбирается ЛЕГАЛЬНЫЙ кардинал:
    не в стену, не лоб встречному, не рогатость посреди чужой ленты, не
    cross-dump во встречную пару; из легальных берётся максимально согласный с
    4-соседями. Итерируем до чистоты; неокрашиваемые (нет легального кандидата
    с поддержкой соседей) нейтрализуются как крайний фолбэк.
    Возвращает (перекрашено, нейтрализовано)."""
    repainted_total = 0
    neutralized_total = 0
    for _ in range(16):
        flagged = violation_cells(flow_x, flow_y, free)
        if not flagged:
            break
        directed = (flow_x != 0.0) | (flow_y != 0.0)
        snapped = snapped_direction(flow_x, flow_y)
        progressed = False
        for x, y in flagged:
            best_direction = None
            best_score = -1
            for candidate in range(4):
                score = _candidate_legal_and_score(flow_x, flow_y, free, x, y, candidate,
                                                   snapped, directed)
                if score is not None and score > best_score:
                    best_direction = candidate
                    best_score = score
            if best_direction is not None:
                flow_x[x, y] = DIR_VECTORS[best_direction][0]
                flow_y[x, y] = DIR_VECTORS[best_direction][1]
                directed[x, y] = True
                snapped[x, y] = best_direction
                repainted_total += 1
                progressed = True
            else:
                flow_x[x, y] = 0.0
                flow_y[x, y] = 0.0
                directed[x, y] = False
                neutralized_total += 1
                progressed = True
        if not progressed:
            break
    residual = violation_cells(flow_x, flow_y, free)
    for x, y in residual:
        flow_x[x, y] = 0.0
        flow_y[x, y] = 0.0
        neutralized_total += 1
    return repainted_total, neutralized_total


def repaint_perpendicular_pockets(flow_x, flow_y, free, dominance=0.7, max_component=40):
    """Перпендикулярные карманы внутри ленты (оранжевые E-клинья у зазубрин
    посреди зелёной S-ленты): компонент одинаково направленных клеток, чьё
    направленное окружение доминируется (>= dominance) ОДНИМ перпендикулярным
    направлением, целиком перекрашивается в него — «можно же просто идти вниз».
    Развязки (смешанное окружение) и крупные структуры (> max_component) не
    трогаются. Возвращает число перекрашенных клеток."""
    rows, cols = free.shape
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    snapped = snapped_direction(flow_x, flow_y)
    visited = np.zeros((rows, cols), dtype=bool)
    repainted = 0
    for sx, sy in np.argwhere(directed):
        if visited[sx, sy]:
            continue
        component_direction = int(snapped[sx, sy])
        component = []
        stack = [(sx, sy)]
        visited[sx, sy] = True
        while stack:
            cx, cy = stack.pop()
            component.append((cx, cy))
            for dx, dy in DIR_VECTORS:
                nx, ny = cx + dx, cy + dy
                if (0 <= nx < rows and 0 <= ny < cols and not visited[nx, ny]
                        and directed[nx, ny] and int(snapped[nx, ny]) == component_direction):
                    visited[nx, ny] = True
                    stack.append((nx, ny))
        if len(component) > max_component:
            continue
        neighbor_counts = collections.Counter()
        component_set = set(component)
        for cx, cy in component:
            for dx, dy in DIR_VECTORS:
                nx, ny = cx + dx, cy + dy
                if (0 <= nx < rows and 0 <= ny < cols and (nx, ny) not in component_set
                        and free[nx, ny] and directed[nx, ny]):
                    neighbor_counts[int(snapped[nx, ny])] += 1
        total_neighbors = sum(neighbor_counts.values())
        if total_neighbors == 0:
            continue
        dominant_direction, dominant_count = neighbor_counts.most_common(1)[0]
        if dominant_count / total_neighbors < dominance:
            continue
        if dominant_direction % 2 == component_direction % 2:
            continue
        for cx, cy in component:
            flow_x[cx, cy] = DIR_VECTORS[dominant_direction][0]
            flow_y[cx, cy] = DIR_VECTORS[dominant_direction][1]
        repainted += len(component)
    return repainted


def axis_align_anomalies(lane_class, free, h_span, v_span, chirality_at_cell,
                         flow_x, flow_y, axis_ratio=2.0):
    """Хирургическое осевое выравнивание ТОЛЬКО аномалий шва: в коридоре с
    однозначной осью (span-ratio >= N) клетки, текущие ПОПЕРЁК оси, и серые
    клетки без директивы красятся по своей половине сечения (запад → юг,
    восток → север при правой хиральности; горизонтально — зеркально).
    Клетки, уже текущие по оси, НЕ трогаются (это не глобальная осевая
    реконструкция). Возвращает число перекрашенных."""
    rows, cols = free.shape
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    snapped = snapped_direction(flow_x, flow_y)
    lane_mask = (lane_class >= LANE_WALL_N) & (lane_class <= LANE_WALL_W)
    west_off, east_off, north_off, south_off = segment_offsets(free)
    chir = np.sign(chirality_at_cell)
    aligned = 0
    vertical_axis = lane_mask & (v_span >= axis_ratio * h_span)
    horizontal_axis = lane_mask & (h_span >= axis_ratio * v_span) & ~vertical_axis
    for x, y in np.argwhere(vertical_axis):
        is_grey = not directed[x, y]
        is_perpendicular = directed[x, y] and int(snapped[x, y]) in (EAST, WEST)
        if not (is_grey or is_perpendicular):
            continue
        south_side = west_off[x, y] <= east_off[x, y]
        sign = 1.0 if south_side else -1.0
        target_x = x + int(sign * chir[x, y])
        if not (0 <= target_x < rows) or not free[target_x, y]:
            continue
        flow_x[x, y] = sign * chir[x, y]
        flow_y[x, y] = 0.0
        aligned += 1
    for x, y in np.argwhere(horizontal_axis):
        is_grey = not directed[x, y]
        is_perpendicular = directed[x, y] and int(snapped[x, y]) in (SOUTH, NORTH)
        if not (is_grey or is_perpendicular):
            continue
        west_side = north_off[x, y] <= south_off[x, y]
        sign = -1.0 if west_side else 1.0
        target_y = y + int(sign * chir[x, y])
        if not (0 <= target_y < cols) or not free[x, target_y]:
            continue
        flow_y[x, y] = sign * chir[x, y]
        flow_x[x, y] = 0.0
        aligned += 1
    return aligned


def fill_undirected_lane_cells(flow_x, flow_y, free, lane_class, allow_rogue=False):
    """Дозаливка серых: направленная полосная клетка без директивы получает
    легальную краску с максимальным согласием соседей (те же проверки, что в
    repaint; allow_rogue=True ослабляет только rogue-правило — одиночный
    «переходник» на контрадикторном шве допустим, коллизионные запреты
    остаются). NARROW остаётся нейтральной by design. Возвращает (залито,
    осталось серыми)."""
    rows, cols = free.shape
    lane_mask = (lane_class >= LANE_WALL_N) & (lane_class <= LANE_WALL_W)
    filled_total = 0
    for _ in range(8):
        directed = (flow_x != 0.0) | (flow_y != 0.0)
        snapped = snapped_direction(flow_x, flow_y)
        grey_cells = np.argwhere(lane_mask & ~directed)
        filled = 0
        for x, y in grey_cells:
            best_direction = None
            best_score = -1
            for candidate in range(4):
                score = _candidate_legal_and_score(flow_x, flow_y, free, x, y, candidate,
                                                   snapped, directed, allow_rogue=allow_rogue)
                if score is not None and score > best_score:
                    best_direction = candidate
                    best_score = score
            if best_direction is not None:
                flow_x[x, y] = DIR_VECTORS[best_direction][0]
                flow_y[x, y] = DIR_VECTORS[best_direction][1]
                directed[x, y] = True
                snapped[x, y] = best_direction
                filled += 1
        filled_total += filled
        if filled == 0:
            break
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    remaining = int((lane_mask & ~directed).sum())
    return filled_total, remaining


def neutralize_residual_violations(flow_x, flow_y, free, halo=0):
    """Финальная гарантия чистоты: клетки, у которых после фикспойнта
    дисциплины остаётся нарушение (head-on / rogue / cross-dump на ломаной
    геометрии), лишаются директивы (поток 0 → нейтральные веса, без 'x').
    Нет директивы — нет неверной директивы. halo=N дополнительно нейтрализует
    directed-соседей нарушителя в chebyshev-радиусе N (шире расчистка узла).
    Итерируем: нейтрализация соседа может открыть новое нарушение.
    Возвращает число нейтрализованных."""
    rows, cols = free.shape
    neutralized_total = 0
    for _ in range(16):
        flagged = violation_cells(flow_x, flow_y, free)
        if not flagged:
            break
        if halo > 0:
            expanded = set(flagged)
            for x, y in flagged:
                for dx in range(-halo, halo + 1):
                    for dy in range(-halo, halo + 1):
                        nx, ny = x + dx, y + dy
                        if 0 <= nx < rows and 0 <= ny < cols and free[nx, ny]:
                            expanded.add((nx, ny))
            flagged = expanded
        for x, y in flagged:
            flow_x[x, y] = 0.0
            flow_y[x, y] = 0.0
        neutralized_total += len(flagged)
    return neutralized_total


def violation_cells(flow_x, flow_y, free):
    """Координаты клеток с нарушениями (та же логика, что validate_flow_field)."""
    rows, cols = free.shape
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    snapped = snapped_direction(flow_x, flow_y)
    flagged = set()
    for x, y in np.argwhere(directed):
        direction = int(snapped[x, y])
        dx, dy = DIR_VECTORS[direction]
        nx, ny = x + dx, y + dy
        if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]:
            flagged.add((x, y))
            continue
        target_ok = free[nx, ny] and directed[nx, ny]
        if target_ok and int(snapped[nx, ny]) == (direction + 2) % 4:
            flagged.add((x, y))
            continue
        if direction in (EAST, WEST):
            neighbor_a, neighbor_b = (x - 1, y), (x + 1, y)
        else:
            neighbor_a, neighbor_b = (x, y - 1), (x, y + 1)
        ax, ay = neighbor_a
        bx, by = neighbor_b
        if (0 <= ax < rows and 0 <= ay < cols and 0 <= bx < rows and 0 <= by < cols
                and free[ax, ay] and free[bx, by] and directed[ax, ay] and directed[bx, by]):
            lane_direction = int(snapped[ax, ay])
            if int(snapped[bx, by]) == lane_direction and lane_direction % 2 != direction % 2:
                flagged.add((x, y))
                continue
        if target_ok:
            target_direction = int(snapped[nx, ny])
            if target_direction % 2 != direction % 2:
                for sx, sy in (neighbor_a, neighbor_b):
                    if (0 <= sx < rows and 0 <= sy < cols and free[sx, sy] and directed[sx, sy]
                            and int(snapped[sx, sy]) == (target_direction + 2) % 4):
                        flagged.add((x, y))
                        break
    return flagged


def count_orphan_cells(flow_x, flow_y, free):
    """Сирота: направленная клетка, ни один 4-сосед которой не течёт в её
    сторону — визуальный мусор и микро-турбулентность на поле."""
    rows, cols = free.shape
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    snapped = snapped_direction(flow_x, flow_y)
    orphans = 0
    for x, y in np.argwhere(directed):
        direction = int(snapped[x, y])
        has_ally = False
        for dx, dy in DIR_VECTORS:
            nx, ny = x + dx, y + dy
            if (0 <= nx < rows and 0 <= ny < cols and free[nx, ny] and directed[nx, ny]
                    and int(snapped[nx, ny]) == direction):
                has_ally = True
                break
        if not has_ally:
            orphans += 1
    return orphans


def validate_flow_field(flow_x, flow_y, free):
    """Валидация полосного поля. Возвращает dict нарушений:
      head_on      — клетка указывает в клетку со встречным потоком (лоб);
      rogue        — перпендикулярная клетка посреди когерентной ленты;
      cross_dump   — точный паттерн юзера «v< / >>»: перпендикулярная клетка
                     ленты сливает поток во ВСТРЕЧНУЮ ленту соседней полосы
                     (A: dir d; B=A+d: dir p⊥d; при этом клетка A-d (откуда
                     стрелка пришла) течёт против p — т.е. d-шаг пересекает
                     разделительную линию двух встречных лент);
      left_feed    — вливание ЛЕВЫМ поворотом (S-клетки льются в E-поток):
                     легально вливаться только по направлению или правым
                     поворотом (E→S→W→N — clockwise)."""
    rows, cols = free.shape
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    snapped = snapped_direction(flow_x, flow_y)
    violations = {"head_on": 0, "rogue": 0, "cross_dump": 0, "wall_feed": 0, "left_feed": 0,
                  "stream_dump": 0}
    feeder_groups = {}
    for x, y in np.argwhere(directed):
        x, y = int(x), int(y)
        direction = int(snapped[x, y])
        dx, dy = DIR_VECTORS[direction]
        nx, ny = x + dx, y + dy
        if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny] or not directed[nx, ny]:
            continue
        receiver = int(snapped[nx, ny])
        if receiver % 2 == direction % 2:
            continue
        if receiver in (EAST, WEST):
            feeder_groups.setdefault(("h", direction, receiver, nx), []).append(y)
        else:
            feeder_groups.setdefault(("v", direction, receiver, ny), []).append(x)
    for group_positions in feeder_groups.values():
        group_positions.sort()
        run_length = 1
        for index in range(1, len(group_positions) + 1):
            if (index < len(group_positions)
                    and group_positions[index] == group_positions[index - 1] + 1):
                run_length += 1
                continue
            if run_length >= 3:
                violations["stream_dump"] += run_length
            run_length = 1
    violations["vortex"] = 0
    for x in range(rows - 1):
        for y in range(cols - 1):
            if not (directed[x, y] and directed[x, y + 1]
                    and directed[x + 1, y] and directed[x + 1, y + 1]):
                continue
            ring = (int(snapped[x, y]), int(snapped[x, y + 1]),
                    int(snapped[x + 1, y + 1]), int(snapped[x + 1, y]))
            if ring in ((EAST, SOUTH, WEST, NORTH), (SOUTH, WEST, NORTH, EAST)):
                violations["vortex"] += 1
    for x, y in np.argwhere(directed):
        direction = int(snapped[x, y])
        dx, dy = DIR_VECTORS[direction]
        nx, ny = x + dx, y + dy
        if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]:
            violations["wall_feed"] += 1
        target_ok = 0 <= nx < rows and 0 <= ny < cols and free[nx, ny] and directed[nx, ny]
        if target_ok and int(snapped[nx, ny]) == (direction + 2) % 4:
            violations["head_on"] += 1
        if target_ok and int(snapped[nx, ny]) == (direction + 3) % 4:
            violations["left_feed"] += 1
        if direction in (EAST, WEST):
            neighbor_a, neighbor_b = (x - 1, y), (x + 1, y)
        else:
            neighbor_a, neighbor_b = (x, y - 1), (x, y + 1)
        ax, ay = neighbor_a
        bx, by = neighbor_b
        if (0 <= ax < rows and 0 <= ay < cols and 0 <= bx < rows and 0 <= by < cols
                and free[ax, ay] and free[bx, by] and directed[ax, ay] and directed[bx, by]):
            lane_direction = int(snapped[ax, ay])
            if int(snapped[bx, by]) == lane_direction and lane_direction % 2 != direction % 2:
                violations["rogue"] += 1
        if target_ok:
            target_direction = int(snapped[nx, ny])
            if target_direction % 2 != direction % 2:
                for sx, sy in ((neighbor_a), (neighbor_b)):
                    if (0 <= sx < rows and 0 <= sy < cols and free[sx, sy] and directed[sx, sy]
                            and int(snapped[sx, sy]) == (target_direction + 2) % 4):
                        violations["cross_dump"] += 1
                        break
    return violations


def build_weights(lane_class, flow_x, flow_y, weights, align_threshold):
    """cost[dir] per cell по типу движения относительно потока: along
    (dot > t) / cross (|dot| <= t) / against (dot < -t); клетки без потока —
    neutral. В narrow-oneway against переопределяется narrow_against.
    Значение 0 = полный блок ('x' в дампе)."""
    rows, cols = lane_class.shape
    against = np.full((rows, cols), weights["against"], dtype=np.int64)
    against[lane_class == NARROW_ONEWAY] = weights["narrow_against"]
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    costs = np.full((4, rows, cols), weights["neutral"], dtype=np.int64)
    for direction, (dx, dy) in enumerate(DIR_VECTORS):
        dot = flow_x * dx + flow_y * dy
        along_mask = directed & (dot > align_threshold)
        cross_mask = directed & (np.abs(dot) <= align_threshold)
        against_mask = directed & (dot < -align_threshold)
        costs[direction][along_mask] = weights["along"]
        costs[direction][cross_mask] = weights["cross"]
        costs[direction][against_mask] = against[against_mask]
    costs[:, lane_class == WALL] = 0
    return costs


def repair_directed_connectivity(free, costs, fallback_weight):
    """Жёсткие блоки ('x') могут создавать ловушки: карманы, из которых нет
    directed-пути назад (диагональный поток у вогнутых углов, dead-end
    one-way-коридоры). Восстанавливаем сильную связность: BFS вперёд/назад от
    опорной клетки, все блокированные рёбра, исходящие из недостижимого кармана
    (или входящие в него), разблокируем fallback-весом. Итерируем до полной
    взаимодостижимости. Возвращает число разблокированных рёбер."""
    rows, cols = free.shape
    cells = np.argwhere(free)
    if len(cells) == 0:
        return 0
    start = tuple(cells[0])
    total = len(cells)
    unblocked = 0

    def bfs_mask(forward):
        seen = np.zeros((rows, cols), dtype=bool)
        seen[start] = True
        stack = [start]
        while stack:
            x, y = stack.pop()
            for direction, (dx, dy) in enumerate(DIR_VECTORS):
                nx, ny = x + dx, y + dy
                if not (0 <= nx < rows and 0 <= ny < cols) or seen[nx, ny] or not free[nx, ny]:
                    continue
                if forward:
                    blocked = costs[direction, x, y] == BLOCKED
                else:
                    blocked = costs[(direction + 2) % 4, nx, ny] == BLOCKED
                if blocked:
                    continue
                seen[nx, ny] = True
                stack.append((nx, ny))
        return seen

    for _ in range(4096):
        forward_seen = bfs_mask(True)
        backward_seen = bfs_mask(False)
        forward_ok = int(forward_seen.sum()) == total
        backward_ok = int(backward_seen.sum()) == total
        if forward_ok and backward_ok:
            break
        opened_this_round = 0
        if not forward_ok:
            pocket = free & ~forward_seen
            for x, y in np.argwhere(forward_seen & free):
                for direction, (dx, dy) in enumerate(DIR_VECTORS):
                    nx, ny = x + dx, y + dy
                    if (0 <= nx < rows and 0 <= ny < cols and pocket[nx, ny]
                            and costs[direction, x, y] == BLOCKED):
                        costs[direction, x, y] = fallback_weight
                        opened_this_round += 1
        else:
            pocket = free & ~backward_seen
            for x, y in np.argwhere(pocket):
                for direction, (dx, dy) in enumerate(DIR_VECTORS):
                    nx, ny = x + dx, y + dy
                    if (0 <= nx < rows and 0 <= ny < cols and backward_seen[nx, ny] and free[nx, ny]
                            and costs[direction, x, y] == BLOCKED):
                        costs[direction, x, y] = fallback_weight
                        opened_this_round += 1
        unblocked += opened_this_round
        if opened_this_round == 0:
            for x, y in np.argwhere(pocket):
                for direction, (dx, dy) in enumerate(DIR_VECTORS):
                    nx, ny = x + dx, y + dy
                    if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]:
                        continue
                    if costs[direction, x, y] == BLOCKED:
                        costs[direction, x, y] = fallback_weight
                        unblocked += 1
                    if costs[(direction + 2) % 4, nx, ny] == BLOCKED:
                        costs[(direction + 2) % 4, nx, ny] = fallback_weight
                        unblocked += 1
    return unblocked


def road_seam_halves(free, road_labels, vertical_road, horizontal_road):
    """Гладкий шов двухполоски: середина сечения дороги, сглаженная вдоль оси
    (|шаг| <= 1 на ряд, двухпроходный slope-limit) — прямые монотонные швы
    вместо дрожания от чётности ширины. Возвращает (west_half, north_half)."""
    rows, cols = free.shape
    west_half = np.zeros((rows, cols), dtype=bool)
    north_half = np.zeros((rows, cols), dtype=bool)

    def smooth_seam(axis_positions, raw_seam):
        forward = {}
        previous = None
        for position in axis_positions:
            target = raw_seam[position]
            if previous is None or position != previous + 1:
                forward[position] = target
            else:
                forward[position] = min(max(target, forward[previous] - 1), forward[previous] + 1)
            previous = position
        backward = {}
        following = None
        for position in reversed(axis_positions):
            target = raw_seam[position]
            if following is None or position != following - 1:
                backward[position] = target
            else:
                backward[position] = min(max(target, backward[following] - 1), backward[following] + 1)
            following = position
        return {position: (forward[position] + backward[position] + 1) // 2
                for position in axis_positions}

    for label in np.unique(road_labels[road_labels > 0]):
        cells = np.argwhere(road_labels == label)
        first_x, first_y = int(cells[0][0]), int(cells[0][1])
        if vertical_road[first_x, first_y]:
            span = {}
            for x, y in cells:
                x, y = int(x), int(y)
                lo, hi = span.get(x, (y, y))
                span[x] = (min(lo, y), max(hi, y))
            positions = sorted(span)
            raw_seam = {x: span[x][0] + (span[x][1] - span[x][0] + 2) // 2 for x in positions}
            seam = smooth_seam(positions, raw_seam)
            for x, y in cells:
                x, y = int(x), int(y)
                lo, hi = span[x]
                boundary = max(lo + 1, min(seam[x], hi)) if hi > lo else hi + 1
                west_half[x, y] = y < boundary
        else:
            span = {}
            for x, y in cells:
                x, y = int(x), int(y)
                lo, hi = span.get(y, (x, x))
                span[y] = (min(lo, x), max(hi, x))
            positions = sorted(span)
            raw_seam = {y: span[y][0] + (span[y][1] - span[y][0] + 2) // 2 for y in positions}
            seam = smooth_seam(positions, raw_seam)
            for x, y in cells:
                x, y = int(x), int(y)
                lo, hi = span[y]
                boundary = max(lo + 1, min(seam[y], hi)) if hi > lo else hi + 1
                north_half[x, y] = x < boundary
    return west_half, north_half


def build_roadlane_field(free, h_span, v_span, chirality_at_cell, axis_ratio=2.0):
    """Режим «как в ручной правке юзера»: детерминированная разметка от дорог.
    1. Дороги (осевые коридоры) — двухполоска по половинам СВОЕГО сечения
       (road-local: проёмы в стенах не сдвигают шов).
    2. Коридоры шириной 1 — односторонние, к открытому концу.
    3. Карманы (узлы, касающиеся ≤1 дороги) — все клетки текут внутрь дороги
       (заливаются ДО дивертеров: фидер не может запереть карман).
    4. Ступеньки шва — одиночный дивертер к своей стене; тупики — U-turn во
       встречную ленту (живое поле: пары лоб-в-лоб не возникают).
    5. Сквозные узлы (≥2 дорог) — ленты продолжаются BFS-ом от границ дорог,
       на углах — одиночные повороты (прямо > направо > налево).
    6. Fixed-point ремонт жёстких нарушений (head_on/wall_feed/rogue) до нуля.
    Возвращает (flow_x, flow_y, stats)."""
    from collections import deque
    rows, cols = free.shape
    road_labels, _ = road_segments(free, h_span, v_span, axis_ratio)
    west_off, east_off, north_off, south_off = segment_offsets(free)
    chir = np.sign(chirality_at_cell)
    flow_x = np.zeros((rows, cols))
    flow_y = np.zeros((rows, cols))

    vertical_road = (road_labels > 0) & (v_span >= axis_ratio * h_span)
    horizontal_road = (road_labels > 0) & ~vertical_road

    def flank_road(x, y, dx, dy):
        for step in (1, 2):
            nx, ny = x + dx * step, y + dy * step
            if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]:
                return -1, None
            label = int(road_labels[nx, ny])
            if label > 0:
                return label, (nx, ny)
        return 0, None

    absorbed_slits = 0
    for _ in range(2):
        progressed = 0
        for x, y in np.argwhere((road_labels == 0) & free):
            x, y = int(x), int(y)
            west_label, west_cell = flank_road(x, y, 0, -1)
            east_label, _ = flank_road(x, y, 0, 1)
            if west_label > 0 and west_label == east_label:
                road_labels[x, y] = west_label
                vertical_road[x, y] = vertical_road[west_cell]
                horizontal_road[x, y] = horizontal_road[west_cell]
                progressed += 1
                continue
            north_label, north_cell = flank_road(x, y, -1, 0)
            south_label, _ = flank_road(x, y, 1, 0)
            if north_label > 0 and north_label == south_label:
                road_labels[x, y] = north_label
                vertical_road[x, y] = vertical_road[north_cell]
                horizontal_road[x, y] = horizontal_road[north_cell]
                progressed += 1
        absorbed_slits += progressed
        if progressed == 0:
            break

    west_half, north_half = road_seam_halves(free, road_labels, vertical_road, horizontal_road)
    flow_x[vertical_road] = np.where(west_half, 1.0, -1.0)[vertical_road] * chir[vertical_road]
    flow_y[horizontal_road] = np.where(north_half, -1.0, 1.0)[horizontal_road] * chir[horizontal_road]

    snapped = snapped_direction(flow_x, flow_y)
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    locked = np.zeros((rows, cols), dtype=bool)

    def paint(x, y, direction):
        flow_x[x, y] = DIR_VECTORS[direction][0]
        flow_y[x, y] = DIR_VECTORS[direction][1]
        snapped[x, y] = direction
        directed[x, y] = True

    def faces_wall(x, y, direction):
        dx, dy = DIR_VECTORS[direction]
        nx, ny = x + dx, y + dy
        return not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]

    def head_on_target(x, y, direction):
        dx, dy = DIR_VECTORS[direction]
        nx, ny = x + dx, y + dy
        return (0 <= nx < rows and 0 <= ny < cols and free[nx, ny] and directed[nx, ny]
                and int(snapped[nx, ny]) == (direction + 2) % 4)

    def incoming_reverse(x, y, direction):
        for incoming, (idx, idy) in enumerate(DIR_VECTORS):
            px, py = x - idx, y - idy
            if (0 <= px < rows and 0 <= py < cols and free[px, py] and directed[px, py]
                    and int(snapped[px, py]) == incoming and incoming == (direction + 2) % 4):
                return True
        return False

    def rogue_here(x, y, direction):
        if direction in (EAST, WEST):
            lateral = ((x - 1, y), (x + 1, y))
        else:
            lateral = ((x, y - 1), (x, y + 1))
        flows = []
        for lx, ly in lateral:
            if 0 <= lx < rows and 0 <= ly < cols and free[lx, ly] and directed[lx, ly]:
                flows.append(int(snapped[lx, ly]))
            else:
                return False
        return flows[0] == flows[1] and flows[0] % 2 != direction % 2

    def completes_stream_run(x, y, direction):
        dx, dy = DIR_VECTORS[direction]
        nx, ny = x + dx, y + dy
        if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny] or not directed[nx, ny]:
            return False
        receiver = int(snapped[nx, ny])
        if receiver % 2 == direction % 2:
            return False
        if direction in (NORTH, SOUTH):
            steps = ((0, -1), (0, 1))
        else:
            steps = ((-1, 0), (1, 0))
        run_length = 1
        for sdx, sdy in steps:
            px, py = x + sdx, y + sdy
            while (0 <= px < rows and 0 <= py < cols and free[px, py] and directed[px, py]
                   and int(snapped[px, py]) == direction):
                tx, ty = px + dx, py + dy
                if (not (0 <= tx < rows and 0 <= ty < cols) or not free[tx, ty]
                        or not directed[tx, ty] or int(snapped[tx, ty]) != receiver):
                    break
                run_length += 1
                px, py = px + sdx, py + sdy
        return run_length >= 3

    def hard_legal(x, y, direction):
        return (not faces_wall(x, y, direction) and not head_on_target(x, y, direction)
                and not incoming_reverse(x, y, direction) and not rogue_here(x, y, direction)
                and not completes_stream_run(x, y, direction))

    corridor_mask = free & ((west_off + east_off == 0) | (north_off + south_off == 0))
    corridor_seen = np.zeros((rows, cols), dtype=bool)
    corridor_cells = 0
    closed_corridors = 0
    for sx, sy in np.argwhere(corridor_mask):
        if corridor_seen[sx, sy]:
            continue
        component = []
        stack = [(int(sx), int(sy))]
        corridor_seen[sx, sy] = True
        while stack:
            cx, cy = stack.pop()
            component.append((cx, cy))
            for dx, dy in DIR_VECTORS:
                nx, ny = cx + dx, cy + dy
                if (0 <= nx < rows and 0 <= ny < cols and corridor_mask[nx, ny]
                        and not corridor_seen[nx, ny]):
                    corridor_seen[nx, ny] = True
                    stack.append((nx, ny))
        component_set = set(component)
        portals = []
        for cx, cy in component:
            for direction, (dx, dy) in enumerate(DIR_VECTORS):
                nx, ny = cx + dx, cy + dy
                if (0 <= nx < rows and 0 <= ny < cols and free[nx, ny]
                        and (nx, ny) not in component_set):
                    portals.append((cx, cy, direction))
        if not portals:
            closed_corridors += 1
            continue
        exit_x, exit_y, exit_direction = max(portals)
        paint(exit_x, exit_y, exit_direction)
        corridor_cells += 1
        order = deque([(exit_x, exit_y)])
        reached = {(exit_x, exit_y)}
        while order:
            cx, cy = order.popleft()
            for dx, dy in DIR_VECTORS:
                nx, ny = cx + dx, cy + dy
                if ((nx, ny) in component_set and (nx, ny) not in reached):
                    reached.add((nx, ny))
                    paint(nx, ny, DIR_VECTORS.index((cx - nx, cy - ny)))
                    corridor_cells += 1
                    order.append((nx, ny))

    def wall_follow_connect(start_x, start_y, heading):
        def passable(px, py):
            return 0 <= px < rows and 0 <= py < cols and free[px, py]

        x, y, h = start_x, start_y, heading
        first_right = (heading + 1) % 4
        if passable(x + DIR_VECTORS[first_right][0], y + DIR_VECTORS[first_right][1]):
            return None
        path = []
        convex_streak = 0
        for _ in range(24):
            right_heading = (h + 1) % 4
            if passable(x + DIR_VECTORS[right_heading][0], y + DIR_VECTORS[right_heading][1]):
                step_heading = right_heading
                convex_streak += 1
                if convex_streak >= 2:
                    return None
            else:
                convex_streak = 0
                if passable(x + DIR_VECTORS[h][0], y + DIR_VECTORS[h][1]):
                    step_heading = h
                else:
                    left_heading = (h + 3) % 4
                    if passable(x + DIR_VECTORS[left_heading][0], y + DIR_VECTORS[left_heading][1]):
                        step_heading = left_heading
                    else:
                        return None
            nx = x + DIR_VECTORS[step_heading][0]
            ny = y + DIR_VECTORS[step_heading][1]
            path.append((x, y, step_heading))
            if directed[nx, ny] and int(snapped[nx, ny]) == heading:
                return path
            x, y, h = nx, ny, step_heading
        return None

    def connect_dying_threads():
        connected = 0
        heads = []
        for x, y in np.argwhere(directed):
            x, y = int(x), int(y)
            flow = int(snapped[x, y])
            dx, dy = DIR_VECTORS[flow]
            nx, ny = x + dx, y + dy
            if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]:
                continue
            if not directed[nx, ny] or int(snapped[nx, ny]) % 2 == flow % 2:
                continue
            thread_length = 0
            bx, by = x, y
            while (0 <= bx < rows and 0 <= by < cols and free[bx, by]
                   and directed[bx, by] and int(snapped[bx, by]) == flow):
                thread_length += 1
                bx, by = bx - dx, by - dy
            receives_feed = False
            for feed_direction, (fdx, fdy) in enumerate(DIR_VECTORS):
                px, py = x - fdx, y - fdy
                if (0 <= px < rows and 0 <= py < cols and free[px, py]
                        and directed[px, py] and int(snapped[px, py]) == feed_direction):
                    receives_feed = True
                    break
            if thread_length < 2 and not receives_feed:
                continue
            heads.append((x, y, flow, int(road_labels[x, y])))
        for x, y, flow, label in sorted(heads):
            if int(snapped[x, y]) != flow:
                continue
            path = wall_follow_connect(x, y, flow)
            if path is None or not 2 <= len(path) <= 12:
                continue
            chain_ok = True
            backup = []
            for px, py, pd in reversed(path):
                if directed[px, py] and int(snapped[px, py]) == pd:
                    continue
                if not hard_legal(px, py, pd):
                    chain_ok = False
                    break
                backup.append((px, py,
                               int(snapped[px, py]) if directed[px, py] else -1))
                paint(px, py, pd)
            if not chain_ok:
                for bx, by, old_direction in reversed(backup):
                    if old_direction >= 0:
                        paint(bx, by, old_direction)
                    else:
                        clear_cell(bx, by)
                continue
            connected += 1
        return connected

    node_mask = (road_labels == 0) & free
    node_component = np.full((rows, cols), -1, dtype=np.int32)
    component_roads = []
    for sx, sy in np.argwhere(node_mask):
        if node_component[sx, sy] >= 0:
            continue
        comp_id = len(component_roads)
        touching = set()
        stack = [(sx, sy)]
        node_component[sx, sy] = comp_id
        while stack:
            cx, cy = stack.pop()
            for dx, dy in DIR_VECTORS:
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < rows and 0 <= ny < cols):
                    continue
                if node_mask[nx, ny] and node_component[nx, ny] < 0:
                    node_component[nx, ny] = comp_id
                    stack.append((nx, ny))
                elif road_labels[nx, ny] > 0:
                    touching.add(int(road_labels[nx, ny]))
        component_roads.append(touching)

    def paint_pocket_bands():
        component_cells = {}
        for x, y in np.argwhere(node_mask):
            comp_id = int(node_component[x, y])
            if len(component_roads[comp_id]) <= 1:
                component_cells.setdefault(comp_id, []).append((int(x), int(y)))
        painted = 0
        for comp_id, cells in sorted(component_cells.items()):
            contacts = collections.Counter()
            for x, y in cells:
                for direction, (dx, dy) in enumerate(DIR_VECTORS):
                    nx, ny = x + dx, y + dy
                    if (0 <= nx < rows and 0 <= ny < cols and road_labels[nx, ny] > 0
                            and directed[nx, ny]):
                        contacts[(direction, int(snapped[nx, ny]))] += 1
            if not contacts:
                continue
            (road_side, lane_direction), _ = contacts.most_common(1)[0]
            if lane_direction % 2 == road_side % 2:
                continue
            min_x = min(cell[0] for cell in cells)
            max_x = max(cell[0] for cell in cells)
            min_y = min(cell[1] for cell in cells)
            max_y = max(cell[1] for cell in cells)
            if road_side in (NORTH, SOUTH):
                band_thickness = max_x - min_x + 1
                band_length = max_y - min_y + 1
            else:
                band_thickness = max_y - min_y + 1
                band_length = max_x - min_x + 1
            if band_thickness > 2 or band_length < 3 * band_thickness:
                continue
            for x, y in sorted(cells):
                if directed[x, y]:
                    continue
                if hard_legal(x, y, lane_direction):
                    paint(x, y, lane_direction)
                    painted += 1
                elif hard_legal(x, y, road_side):
                    paint(x, y, road_side)
                    painted += 1
        return painted

    def fill_pocket_components():
        queue = deque()
        parent_dir = np.full((rows, cols), -1, dtype=np.int8)
        for x, y in np.argwhere(node_mask):
            if len(component_roads[node_component[x, y]]) > 1 or directed[x, y]:
                continue
            for direction, (dx, dy) in enumerate(DIR_VECTORS):
                nx, ny = x + dx, y + dy
                if 0 <= nx < rows and 0 <= ny < cols and road_labels[nx, ny] > 0:
                    parent_dir[x, y] = direction
                    queue.append((x, y))
                    break
        while queue:
            cx, cy = queue.popleft()
            if directed[cx, cy]:
                continue
            preferred = int(parent_dir[cx, cy])
            chosen = None
            for candidate in (preferred, (preferred + 1) % 4, (preferred + 3) % 4):
                if hard_legal(cx, cy, candidate):
                    chosen = candidate
                    break
            if chosen is None:
                continue
            paint(cx, cy, chosen)
            for dx, dy in DIR_VECTORS:
                nx, ny = cx + dx, cy + dy
                if (0 <= nx < rows and 0 <= ny < cols and node_mask[nx, ny]
                        and not directed[nx, ny] and parent_dir[nx, ny] < 0
                        and len(component_roads[node_component[nx, ny]]) <= 1):
                    parent_dir[nx, ny] = DIR_VECTORS.index((-dx, -dy))
                    queue.append((nx, ny))

    def paint_merge_tapers(component_set, taper_labels):
        """45°-клинья терминирующих дорог в прошиваемый узел: каждая линия
        полосы продолжается в узел на глубину своего расстояния от шва —
        у шва поворот сразу, у своей стены глубже всего (референс юзера)."""
        contact_lines = {}
        for x, y in component_set:
            for direction, (dx, dy) in enumerate(DIR_VECTORS):
                nx, ny = x + dx, y + dy
                if not (0 <= nx < rows and 0 <= ny < cols) or road_labels[nx, ny] <= 0:
                    continue
                if int(road_labels[nx, ny]) not in taper_labels or not directed[nx, ny]:
                    continue
                group = (int(road_labels[nx, ny]), direction)
                line = y if direction in (NORTH, SOUTH) else x
                contact_lines.setdefault(group, {})[line] = (int(snapped[nx, ny]), (x, y))
        for (label, direction), lines in sorted(contact_lines.items()):
            into_box = (direction + 2) % 4
            box_dx, box_dy = DIR_VECTORS[into_box]
            for lane_flow in sorted(set(flow for flow, _ in lines.values())):
                if lane_flow % 2 != into_box % 2:
                    continue
                lane_lines = {line: cell for line, (flow, cell) in lines.items()
                              if flow == lane_flow}
                if not lane_lines:
                    continue
                if lane_flow in (SOUTH, WEST):
                    seam_line = max(lane_lines)
                else:
                    seam_line = min(lane_lines)
                for line, (start_x, start_y) in sorted(lane_lines.items()):
                    depth = abs(line - seam_line)
                    cx, cy = start_x, start_y
                    for _ in range(depth):
                        if (cx, cy) not in component_set or directed[cx, cy]:
                            break
                        if not hard_legal(cx, cy, lane_flow):
                            break
                        paint(cx, cy, lane_flow)
                        cx += box_dx
                        cy += box_dy

    def fill_through_components():
        component_cells = {}
        for x, y in np.argwhere(node_mask):
            comp_id = int(node_component[x, y])
            if len(component_roads[comp_id]) > 1:
                component_cells.setdefault(comp_id, []).append((int(x), int(y)))
        for comp_id, cells in sorted(component_cells.items()):
            horizontal_labels = set()
            vertical_labels = set()
            horizontal_sides = set()
            vertical_sides = set()
            horizontal_contact = 0
            vertical_contact = 0
            for x, y in cells:
                for direction, (dx, dy) in enumerate(DIR_VECTORS):
                    nx, ny = x + dx, y + dy
                    if 0 <= nx < rows and 0 <= ny < cols and road_labels[nx, ny] > 0:
                        label = int(road_labels[nx, ny])
                        if horizontal_road[nx, ny]:
                            horizontal_labels.add(label)
                            horizontal_sides.add(direction)
                            horizontal_contact += 1
                        else:
                            vertical_labels.add(label)
                            vertical_sides.add(direction)
                            vertical_contact += 1
            phases = []
            if horizontal_labels and vertical_labels:
                horizontal_through = EAST in horizontal_sides and WEST in horizontal_sides
                vertical_through = NORTH in vertical_sides and SOUTH in vertical_sides
                if horizontal_through:
                    horizontal_first = True
                elif vertical_through:
                    horizontal_first = False
                else:
                    horizontal_first = horizontal_contact >= vertical_contact
                if horizontal_first:
                    phases = [horizontal_labels, vertical_labels]
                else:
                    phases = [vertical_labels, horizontal_labels]
            elif horizontal_labels:
                phases.append(horizontal_labels)
            elif vertical_labels:
                phases.append(vertical_labels)
            if len(phases) == 2:
                paint_merge_tapers(set(cells), phases[1])
            for phase_labels in phases:
                queue = deque()
                parent_dir_local = {}
                for x, y in cells:
                    if directed[x, y]:
                        continue
                    for direction, (dx, dy) in enumerate(DIR_VECTORS):
                        nx, ny = x + dx, y + dy
                        if (0 <= nx < rows and 0 <= ny < cols and road_labels[nx, ny] > 0
                                and int(road_labels[nx, ny]) in phase_labels
                                and directed[nx, ny]):
                            parent_dir_local[(x, y)] = (int(snapped[nx, ny]), direction)
                            queue.append((x, y))
                            break
                while queue:
                    cx, cy = queue.popleft()
                    if directed[cx, cy]:
                        continue
                    preferred, road_merge = parent_dir_local[(cx, cy)]
                    candidates = [preferred]
                    if road_merge is not None and road_merge not in candidates:
                        candidates.append(road_merge)
                    for turn in ((preferred + 1) % 4, (preferred + 3) % 4):
                        if turn not in candidates:
                            candidates.append(turn)
                    chosen = None
                    for candidate in candidates:
                        if hard_legal(cx, cy, candidate):
                            chosen = candidate
                            break
                    if chosen is None:
                        continue
                    paint(cx, cy, chosen)
                    for dx, dy in DIR_VECTORS:
                        nx, ny = cx + dx, cy + dy
                        if (0 <= nx < rows and 0 <= ny < cols and node_mask[nx, ny]
                                and not directed[nx, ny] and (nx, ny) not in parent_dir_local
                                and node_component[nx, ny] == comp_id):
                            parent_dir_local[(nx, ny)] = (chosen, None)
                            queue.append((nx, ny))

    band_cells = paint_pocket_bands()
    fill_pocket_components()

    diverters = 0
    for x, y in np.argwhere(road_labels > 0):
        if not directed[x, y]:
            continue
        direction = int(snapped[x, y])
        blocked_by_wall = faces_wall(x, y, direction)
        blocked_head_on = head_on_target(x, y, direction)
        if not blocked_by_wall and not blocked_head_on:
            continue
        if vertical_road[x, y]:
            to_wall = WEST if west_half[x, y] else EAST
        else:
            to_wall = NORTH if north_half[x, y] else SOUTH
        away = (to_wall + 2) % 4
        if blocked_head_on:
            order = (to_wall, away)
        else:
            side_x = x + DIR_VECTORS[to_wall][0]
            side_y = y + DIR_VECTORS[to_wall][1]
            around_x = side_x + DIR_VECTORS[direction][0]
            around_y = side_y + DIR_VECTORS[direction][1]
            bump_detour = (0 <= side_x < rows and 0 <= side_y < cols
                           and road_labels[side_x, side_y] == road_labels[x, y]
                           and 0 <= around_x < rows and 0 <= around_y < cols
                           and free[around_x, around_y])
            order = (to_wall, away) if bump_detour else (away, to_wall)
        for candidate in order:
            if hard_legal(x, y, candidate):
                paint(x, y, candidate)
                diverters += 1
                break

    fill_through_components()

    def feeder_runs(minimum_run):
        groups = {}
        for x, y in np.argwhere(directed):
            x, y = int(x), int(y)
            direction = int(snapped[x, y])
            dx, dy = DIR_VECTORS[direction]
            nx, ny = x + dx, y + dy
            if (not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]
                    or not directed[nx, ny]):
                continue
            receiver = int(snapped[nx, ny])
            if receiver % 2 == direction % 2:
                continue
            if receiver in (EAST, WEST):
                groups.setdefault((direction, receiver, nx), []).append((y, x, y))
            else:
                groups.setdefault((direction, receiver, ny), []).append((x, x, y))
        runs = []
        for (direction, receiver, _), members in sorted(groups.items()):
            members.sort()
            current = [members[0]]
            for member in members[1:] + [(None, None, None)]:
                if member[0] is not None and member[0] == current[-1][0] + 1:
                    current.append(member)
                    continue
                if len(current) >= minimum_run:
                    runs.append((receiver, [(mx, my) for _, mx, my in current]))
                if member[0] is not None:
                    current = [member]
        return runs

    def dissolve_stream_dumps(minimum_run=3, allow_locked=False):
        converted = 0
        for _ in range(24):
            progressed = 0
            for receiver, run_cells in feeder_runs(minimum_run):
                if receiver == WEST:
                    keep = max(run_cells, key=lambda cell: cell[1])
                elif receiver == EAST:
                    keep = min(run_cells, key=lambda cell: cell[1])
                elif receiver == SOUTH:
                    keep = min(run_cells, key=lambda cell: cell[0])
                else:
                    keep = max(run_cells, key=lambda cell: cell[0])
                for cx, cy in run_cells:
                    if (cx, cy) == keep:
                        continue
                    if locked[cx, cy] and not allow_locked:
                        continue
                    if hard_legal(cx, cy, receiver):
                        paint(cx, cy, receiver)
                        locked[cx, cy] = False
                        progressed += 1
            converted += progressed
            if progressed == 0:
                break
        return converted

    def break_vortices():
        broken = 0
        for x in range(rows - 1):
            for y in range(cols - 1):
                if not (directed[x, y] and directed[x, y + 1]
                        and directed[x + 1, y] and directed[x + 1, y + 1]):
                    continue
                ring = (int(snapped[x, y]), int(snapped[x, y + 1]),
                        int(snapped[x + 1, y + 1]), int(snapped[x + 1, y]))
                if ring not in ((EAST, SOUTH, WEST, NORTH), (SOUTH, WEST, NORTH, EAST)):
                    continue
                loop_cells = [(x, y), (x, y + 1), (x + 1, y + 1), (x + 1, y)]
                loop_set = set(loop_cells)
                fixed = False
                for cx, cy in loop_cells:
                    if locked[cx, cy]:
                        continue
                    current = int(snapped[cx, cy])
                    best = None
                    best_score = -1
                    for candidate in range(4):
                        if candidate == current or not hard_legal(cx, cy, candidate):
                            continue
                        target = (cx + DIR_VECTORS[candidate][0], cy + DIR_VECTORS[candidate][1])
                        if target in loop_set:
                            continue
                        score = _candidate_legal_and_score(flow_x, flow_y, free, cx, cy,
                                                           candidate, snapped, directed)
                        if score is not None and score > best_score:
                            best = candidate
                            best_score = score
                    if best is not None:
                        paint(cx, cy, best)
                        broken += 1
                        fixed = True
                        break
                if not fixed:
                    if (drain_search(loop_cells, strict=True)
                            or drain_search(loop_cells, strict=True, allow_locked=True)):
                        broken += 1
        return broken

    def has_feeder(x, y):
        for feed_direction, (fdx, fdy) in enumerate(DIR_VECTORS):
            px, py = x - fdx, y - fdy
            if (0 <= px < rows and 0 <= py < cols and free[px, py]
                    and directed[px, py] and int(snapped[px, py]) == feed_direction):
                return True
        return False

    def straighten_unjustified_uturns():
        fixed = 0
        for x, y in np.argwhere(directed):
            x, y = int(x), int(y)
            direction = int(snapped[x, y])
            dx, dy = DIR_VECTORS[direction]
            nx, ny = x + dx, y + dy
            if not (0 <= nx < rows and 0 <= ny < cols) or not directed[nx, ny]:
                continue
            for feed_direction, (fdx, fdy) in enumerate(DIR_VECTORS):
                if feed_direction % 2 == direction % 2:
                    continue
                px, py = x - fdx, y - fdy
                if (not (0 <= px < rows and 0 <= py < cols) or not free[px, py]
                        or not directed[px, py]
                        or int(snapped[px, py]) != feed_direction):
                    continue
                if int(snapped[nx, ny]) != (feed_direction + 2) % 4:
                    continue
                if hard_legal(x, y, feed_direction):
                    paint(x, y, feed_direction)
                    locked[x, y] = False
                    fixed += 1
                break
        return fixed

    def base_lane_direction(x, y):
        if road_labels[x, y] <= 0:
            return None
        if vertical_road[x, y]:
            return SOUTH if west_half[x, y] else NORTH
        return WEST if north_half[x, y] else EAST

    def erode_sourceless_stubs():
        eroded = 0
        for _ in range(8):
            progressed = 0
            for x, y in np.argwhere(directed):
                x, y = int(x), int(y)
                direction = int(snapped[x, y])
                if has_feeder(x, y):
                    continue
                candidates = []
                base = base_lane_direction(x, y)
                if base is not None and base % 2 != direction % 2:
                    candidates.append(base)
                if direction in (EAST, WEST):
                    laterals = ((x - 1, y), (x + 1, y))
                else:
                    laterals = ((x, y - 1), (x, y + 1))
                for lx, ly in laterals:
                    if (0 <= lx < rows and 0 <= ly < cols and free[lx, ly]
                            and directed[lx, ly]):
                        lateral_direction = int(snapped[lx, ly])
                        if (lateral_direction % 2 != direction % 2
                                and lateral_direction not in candidates):
                            candidates.append(lateral_direction)
                for candidate in candidates:
                    if hard_legal(x, y, candidate):
                        paint(x, y, candidate)
                        locked[x, y] = False
                        progressed += 1
                        break
            eroded += progressed
            if progressed == 0:
                break
        return eroded

    def fill_sweep():
        filled = 0
        for _ in range(12):
            progressed = 0
            for x, y in np.argwhere(free & ~directed):
                best = None
                best_score = -1
                for candidate in range(4):
                    score = _candidate_legal_and_score(flow_x, flow_y, free, x, y, candidate,
                                                       snapped, directed)
                    if score is not None and score > best_score:
                        best = candidate
                        best_score = score
                if best is None:
                    for candidate in range(4):
                        if hard_legal(x, y, candidate):
                            best = candidate
                            break
                if best is not None:
                    paint(x, y, best)
                    progressed += 1
            filled += progressed
            if progressed == 0:
                break
        return filled

    def hard_violating(x, y):
        direction = int(snapped[x, y])
        return (faces_wall(x, y, direction) or head_on_target(x, y, direction)
                or rogue_here(x, y, direction))

    def hard_violations():
        return [(int(x), int(y)) for x, y in np.argwhere(directed) if hard_violating(x, y)]

    def repair_sweep():
        repainted = 0
        for _ in range(24):
            flagged = hard_violations()
            if not flagged:
                break
            progressed = False
            for x, y in flagged:
                if locked[x, y]:
                    continue
                current = int(snapped[x, y])
                best = None
                best_score = -1
                for candidate in range(4):
                    score = _candidate_legal_and_score(flow_x, flow_y, free, x, y, candidate,
                                                       snapped, directed)
                    if score is not None and score > best_score:
                        best = candidate
                        best_score = score
                if best is None:
                    for candidate in ((current + 1) % 4, (current + 3) % 4, (current + 2) % 4):
                        if hard_legal(x, y, candidate):
                            best = candidate
                            break
                if best is not None and best != current:
                    paint(x, y, best)
                    repainted += 1
                    progressed = True
            if not progressed:
                break
        return repainted

    def clear_cell(x, y):
        flow_x[x, y] = 0.0
        flow_y[x, y] = 0.0
        directed[x, y] = False

    def try_pair_turn(x, y, allow_locked=False):
        for candidate in range(4):
            if (faces_wall(x, y, candidate) or head_on_target(x, y, candidate)
                    or incoming_reverse(x, y, candidate)):
                continue
            if not rogue_here(x, y, candidate):
                continue
            if candidate in (EAST, WEST):
                laterals = ((x - 1, y), (x + 1, y))
            else:
                laterals = ((x, y - 1), (x, y + 1))
            for lx, ly in laterals:
                if locked[lx, ly] and not allow_locked:
                    continue
                feeds_into = DIR_VECTORS.index((x - lx, y - ly))
                if int(snapped[lx, ly]) != feeds_into:
                    continue
                previous = int(snapped[lx, ly])
                if not hard_legal(lx, ly, candidate):
                    continue
                paint(lx, ly, candidate)
                if hard_legal(x, y, candidate):
                    paint(x, y, candidate)
                    locked[lx, ly] = False
                    return True
                paint(lx, ly, previous)
        return False

    def drain_search(root_cells, strict, allow_locked=False):
        parent = {cell: None for cell in root_cells}
        queue = deque(root_cells)
        while queue:
            ux, uy = queue.popleft()
            for feed_direction, (dx, dy) in enumerate(DIR_VECTORS):
                vx, vy = ux - dx, uy - dy
                if not (0 <= vx < rows and 0 <= vy < cols) or (vx, vy) in parent:
                    continue
                if not free[vx, vy] or not directed[vx, vy]:
                    continue
                if locked[vx, vy] and not allow_locked:
                    continue
                if int(snapped[vx, vy]) != feed_direction:
                    continue
                parent[(vx, vy)] = (ux, uy)
                alternative = None
                for candidate in range(4):
                    if candidate == feed_direction:
                        continue
                    target = (vx + DIR_VECTORS[candidate][0], vy + DIR_VECTORS[candidate][1])
                    if strict and target in parent:
                        continue
                    if not strict and target in root_cells:
                        continue
                    if hard_legal(vx, vy, candidate):
                        alternative = candidate
                        break
                if alternative is None:
                    if len(parent) <= 400:
                        queue.append((vx, vy))
                    continue
                backup = [(vx, vy, int(snapped[vx, vy]), True)]
                paint(vx, vy, alternative)
                chain_ok = True
                current = (vx, vy)
                nxt = parent[current]
                while nxt is not None:
                    step = DIR_VECTORS.index((current[0] - nxt[0], current[1] - nxt[1]))
                    if locked[nxt] and not allow_locked:
                        chain_ok = False
                        break
                    was_directed = bool(directed[nxt])
                    old_direction = int(snapped[nxt]) if was_directed else -1
                    if not hard_legal(nxt[0], nxt[1], step):
                        chain_ok = False
                        break
                    backup.append((nxt[0], nxt[1], old_direction, was_directed))
                    paint(nxt[0], nxt[1], step)
                    locked[nxt] = False
                    current = nxt
                    nxt = parent[current]
                if chain_ok:
                    locked[vx, vy] = False
                    return True
                for bx, by, old_direction, was_directed in reversed(backup):
                    if was_directed and old_direction >= 0:
                        paint(bx, by, old_direction)
                    else:
                        clear_cell(bx, by)
        return False

    def unchoke_sinks():
        resolved = 0
        targets = []
        for x, y in np.argwhere(free):
            x, y = int(x), int(y)
            if directed[x, y] and not hard_violating(x, y):
                continue
            if any(hard_legal(x, y, candidate) for candidate in range(4)):
                continue
            targets.append((x, y))
        for gx, gy in targets:
            if directed[gx, gy] and not hard_violating(gx, gy):
                continue
            if any(hard_legal(gx, gy, candidate) for candidate in range(4)):
                continue
            if try_pair_turn(gx, gy) or try_pair_turn(gx, gy, allow_locked=True):
                resolved += 1
                continue
            if (drain_search([(gx, gy)], strict=True)
                    or drain_search([(gx, gy)], strict=False)
                    or drain_search([(gx, gy)], strict=True, allow_locked=True)):
                resolved += 1
        return resolved

    dissolved_total = dissolve_stream_dumps()
    filled_total = fill_sweep()
    repainted_total = 0
    unchoked_total = 0
    unresolved_total = 0
    vortices_broken = 0
    for attempt in range(12):
        repainted_total += repair_sweep()
        unchoked_total += unchoke_sinks()
        filled_total += fill_sweep()
        dissolved_total += dissolve_stream_dumps()
        vortices_broken += break_vortices()
        flagged = hard_violations()
        if not flagged and not (free & ~directed).any():
            break
        if attempt >= 7 and flagged:
            for x, y in flagged:
                clear_cell(x, y)
            unresolved_total += len(flagged)
            filled_total += fill_sweep()
    for _ in range(4):
        if not hard_violations() and not (free & ~directed).any():
            break
        unchoked_total += unchoke_sinks()
        filled_total += fill_sweep()
        repainted_total += repair_sweep()
    lane_tips_connected = connect_dying_threads()
    lane_tips_connected += connect_dying_threads()
    for _ in range(4):
        dissolved_now = dissolve_stream_dumps()
        dissolved_now += dissolve_stream_dumps(allow_locked=True)
        dissolved_total += dissolved_now
        vortices_broken += break_vortices()
        repainted_total += repair_sweep()
        filled_total += fill_sweep()
        if dissolved_now == 0 and not hard_violations():
            break
    for x, y in hard_violations():
        clear_cell(x, y)
        unresolved_total += 1
    uturns_straightened = 0
    stubs_eroded = 0
    for _ in range(12):
        flagged = hard_violations()
        for x, y in flagged:
            clear_cell(x, y)
        unresolved_total += len(flagged)
        uturns_now = straighten_unjustified_uturns()
        stubs_now = erode_sourceless_stubs()
        uturns_straightened += uturns_now
        stubs_eroded += stubs_now
        unchoked_total += unchoke_sinks()
        repainted_total += repair_sweep()
        vortices_broken += break_vortices()
        dissolved_final = dissolve_stream_dumps() + dissolve_stream_dumps(allow_locked=True)
        dissolved_total += dissolved_final
        filled_total += fill_sweep()
        if (not flagged and uturns_now + stubs_now + dissolved_final == 0
                and not (free & ~directed).any() and not hard_violations()):
            break
    
    for x, y in hard_violations():
        clear_cell(x, y)
        unresolved_total += 1
    grey_left = int((free & ~directed).sum())
    stats = {
        "diverters": diverters,
        "band_cells": band_cells,
        "absorbed_slits": absorbed_slits,
        "corridor_cells": corridor_cells,
        "closed_corridors": closed_corridors,
        "lane_tips_connected": lane_tips_connected,
        "filled": filled_total,
        "repainted": repainted_total,
        "dissolved_dumps": dissolved_total,
        "vortices_broken": vortices_broken,
        "unchoked": unchoked_total,
        "uturns_straightened": uturns_straightened,
        "stubs_eroded": stubs_eroded,
        "unresolved_neutralized": unresolved_total,
        "grey_left": grey_left,
    }
    return flow_x, flow_y, stats


def resolve_nodes_from_roads(flow_x, flow_y, free, road_labels):
    """Причёсывание узлов без каскада: дороги заморожены, узловые клетки
    стираются и заливаются заново ОТ ГРАНИЦ дорог внутрь (BFS-порядок) —
    полосы гладко продолжаются в узел и сами образуют повороты. Валидационная
    зачистка — только внутри узлов. Возвращает (залито, soft-остаток)."""
    rows, cols = free.shape
    node_mask = (road_labels == 0) & free
    flow_x[node_mask] = 0.0
    flow_y[node_mask] = 0.0

    from collections import deque
    depth = np.full((rows, cols), -1, dtype=np.int32)
    queue = deque()
    for x, y in np.argwhere(node_mask):
        for dx, dy in DIR_VECTORS:
            nx, ny = x + dx, y + dy
            if 0 <= nx < rows and 0 <= ny < cols and road_labels[nx, ny] > 0:
                depth[x, y] = 0
                queue.append((x, y))
                break
    while queue:
        cx, cy = queue.popleft()
        for dx, dy in DIR_VECTORS:
            nx, ny = cx + dx, cy + dy
            if (0 <= nx < rows and 0 <= ny < cols and node_mask[nx, ny]
                    and depth[nx, ny] < 0):
                depth[nx, ny] = depth[cx, cy] + 1
                queue.append((nx, ny))

    node_cells_ordered = sorted([tuple(c) for c in np.argwhere(node_mask & (depth >= 0))],
                                key=lambda cell: depth[cell])
    filled = 0
    for _ in range(6):
        directed = (flow_x != 0.0) | (flow_y != 0.0)
        snapped = snapped_direction(flow_x, flow_y)
        progressed = 0
        for x, y in node_cells_ordered:
            if directed[x, y]:
                continue
            best_direction = None
            best_score = -1
            for candidate in range(4):
                score = _candidate_legal_and_score(flow_x, flow_y, free, x, y, candidate,
                                                   snapped, directed)
                if score is not None and score > best_score:
                    best_direction = candidate
                    best_score = score
            if best_direction is not None:
                flow_x[x, y] = DIR_VECTORS[best_direction][0]
                flow_y[x, y] = DIR_VECTORS[best_direction][1]
                directed[x, y] = True
                snapped[x, y] = best_direction
                progressed += 1
        filled += progressed
        if progressed == 0:
            break
    soft_left = int((node_mask & ~((flow_x != 0.0) | (flow_y != 0.0))).sum())
    return filled, soft_left


def comb_junction_rotaries(flow_x, flow_y, free, road_labels, min_node_cells=8):
    """Причёсывание узлов-развязок: крупные узловые компоненты (road_labels==0)
    красятся КОЛЬЦОМ — правостороннее круговое движение (центр узла слева от
    потока): flow = -rot90(вектор к центру), снап к кардиналу, клетки с
    кардиналом в стену получают обратный знак (внешнее кольцо). Стыки с лентами
    долечивает последующий цикл дисциплины. Возвращает число окрашенных."""
    rows, cols = free.shape
    node_mask = (road_labels == 0) & free
    visited = np.zeros((rows, cols), dtype=bool)
    painted = 0
    for sx, sy in np.argwhere(node_mask):
        if visited[sx, sy]:
            continue
        component = []
        stack = [(sx, sy)]
        visited[sx, sy] = True
        while stack:
            cx, cy = stack.pop()
            component.append((cx, cy))
            for dx, dy in DIR_VECTORS:
                nx, ny = cx + dx, cy + dy
                if (0 <= nx < rows and 0 <= ny < cols and node_mask[nx, ny]
                        and not visited[nx, ny]):
                    visited[nx, ny] = True
                    stack.append((nx, ny))
        if len(component) < min_node_cells:
            continue
        min_x = min(cell[0] for cell in component)
        max_x = max(cell[0] for cell in component)
        min_y = min(cell[1] for cell in component)
        max_y = max(cell[1] for cell in component)
        bbox_fill = len(component) / ((max_x - min_x + 1) * (max_y - min_y + 1))
        if bbox_fill < 0.55:
            continue
        center_x = sum(cell[0] for cell in component) / len(component)
        center_y = sum(cell[1] for cell in component) / len(component)
        if (int(round(center_x)), int(round(center_y))) not in set(component):
            continue
        for cx, cy in component:
            radial_x = center_x - cx
            radial_y = center_y - cy
            norm = math.hypot(radial_x, radial_y)
            if norm < 1e-9:
                continue
            tangent_x = radial_y / norm
            tangent_y = -radial_x / norm
            direction = int(np.round(math.atan2(tangent_x, tangent_y) / (math.pi / 2))) % 4
            dx, dy = DIR_VECTORS[direction]
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]:
                direction = (direction + 2) % 4
                dx, dy = DIR_VECTORS[direction]
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]:
                    continue
            flow_x[cx, cy] = DIR_VECTORS[direction][0]
            flow_y[cx, cy] = DIR_VECTORS[direction][1]
            painted += 1
    return painted


def paint_soft_boxes(flow_x, flow_y, free, lane_class):
    """Директива юзера «ничего серого»: оставшиеся серые полосные клетки — боксы
    развязок, где любой жёсткий кардинал создаёт коллизионную структуру. Красим
    их консенсусом соседей (только не в стену), но помечаем SOFT: стрелка есть,
    'x'-блоков нет — все 4 стороны открыты, семантика перекрёстка сохранена.
    Возвращает (окрашено, soft-маска)."""
    rows, cols = free.shape
    lane_mask = (lane_class >= LANE_WALL_N) & (lane_class <= LANE_WALL_W)
    soft_mask = np.zeros((rows, cols), dtype=bool)
    painted = 0
    for _ in range(8):
        directed = (flow_x != 0.0) | (flow_y != 0.0)
        snapped = snapped_direction(flow_x, flow_y)
        grey_cells = np.argwhere(lane_mask & ~directed)
        progressed = 0
        for x, y in grey_cells:
            best_direction = None
            best_score = -999
            for candidate in range(4):
                dx, dy = DIR_VECTORS[candidate]
                nx, ny = x + dx, y + dy
                if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny]:
                    continue
                score = 2 if directed[nx, ny] and int(snapped[nx, ny]) == candidate else 0
                if directed[nx, ny] and int(snapped[nx, ny]) == (candidate + 2) % 4:
                    score -= 2
                for ndx, ndy in DIR_VECTORS:
                    mx, my = x + ndx, y + ndy
                    if (0 <= mx < rows and 0 <= my < cols and free[mx, my] and directed[mx, my]
                            and int(snapped[mx, my]) == candidate):
                        score += 1
                if score > best_score:
                    best_direction = candidate
                    best_score = score
            if best_direction is not None:
                flow_x[x, y] = DIR_VECTORS[best_direction][0]
                flow_y[x, y] = DIR_VECTORS[best_direction][1]
                soft_mask[x, y] = True
                progressed += 1
        painted += progressed
        if progressed == 0:
            break
    return painted, soft_mask


def outward_cross_blocks(costs, flow_x, flow_y, free, wall_dx, wall_dy, soft_mask):
    """Асимметричная мембрана полосы — то, что диагональное поле давало случайно:
    у направленной клетки блокируется cross-ребро, направленное ОТ ближайшей
    стены (дрейф к осевой/встречке нельзя, вливание обратно к стене можно).
    SOFT-боксы не трогаются. Возвращает число блоков."""
    rows, cols = free.shape
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    snapped = snapped_direction(flow_x, flow_y)
    blocked = 0
    for x, y in np.argwhere(directed):
        if soft_mask[x, y]:
            continue
        direction = int(snapped[x, y])
        away_x, away_y = -wall_dx[x, y], -wall_dy[x, y]
        best_cross = None
        best_dot = 0.0
        for cross_candidate in ((direction + 1) % 4, (direction + 3) % 4):
            cdx, cdy = DIR_VECTORS[cross_candidate]
            dot = away_x * cdx + away_y * cdy
            if dot > best_dot:
                best_dot = dot
                best_cross = cross_candidate
        if best_cross is None:
            continue
        if costs[best_cross, x, y] != BLOCKED:
            costs[best_cross, x, y] = BLOCKED
            blocked += 1
    return blocked


def left_feed_penalty_pass(costs, flow_x, flow_y, free, penalty):
    """Левые вливания (along в поток левого поворота) не запрещаем — геометрия
    T-развязок их требует — а ценим: конкретное along-ребро нарушителя получает
    вес penalty. HM выбирает: дорогое левое вливание или объезд правыми.
    Возвращает число подорожавших рёбер."""
    rows, cols = free.shape
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    snapped = snapped_direction(flow_x, flow_y)
    penalized = 0
    for x, y in np.argwhere(directed):
        direction = int(snapped[x, y])
        dx, dy = DIR_VECTORS[direction]
        nx, ny = x + dx, y + dy
        if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny] or not directed[nx, ny]:
            continue
        if int(snapped[nx, ny]) != (direction + 3) % 4:
            continue
        if costs[direction, x, y] != BLOCKED and costs[direction, x, y] < penalty:
            costs[direction, x, y] = penalty
            penalized += 1
    return penalized


def solid_median_blocks(costs, flow_x, flow_y, free):
    """Сплошная разделительная: клетке запрещается ПОПЕРЕЧНЫЙ шаг в соседа со
    ВСТРЕЧНЫМ потоком ('x' на cross-ребре в сторону встречной ленты). Диагональное
    поле давало этот эффект случайно (2 блока на клетку у швов) и выигрывало у
    «чистого» кардинального на −15% — возвращаем строгость шва явно: пересечь
    осевую можно только через развязки/клапаны repair-pass'а.
    Возвращает число заблокированных рёбер."""
    rows, cols = free.shape
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    snapped = snapped_direction(flow_x, flow_y)
    blocked_edges = 0
    for x, y in np.argwhere(directed):
        direction = int(snapped[x, y])
        for perpendicular in ((direction + 1) % 4, (direction + 3) % 4):
            dx, dy = DIR_VECTORS[perpendicular]
            nx, ny = x + dx, y + dy
            if not (0 <= nx < rows and 0 <= ny < cols) or not free[nx, ny] or not directed[nx, ny]:
                continue
            if int(snapped[nx, ny]) != (direction + 2) % 4:
                continue
            if costs[perpendicular, x, y] != BLOCKED:
                costs[perpendicular, x, y] = BLOCKED
                blocked_edges += 1
    return blocked_edges


def directed_strongly_connected(free, costs):
    """Проверка: по FW-рёбрам (вес != BLOCKED) все free-клетки взаимодостижимы."""
    rows, cols = free.shape
    cells = np.argwhere(free)
    if len(cells) == 0:
        return True
    start = tuple(cells[0])
    total = len(cells)

    def bfs(forward):
        seen = np.zeros((rows, cols), dtype=bool)
        seen[start] = True
        stack = [start]
        visited = 1
        while stack:
            x, y = stack.pop()
            for direction, (dx, dy) in enumerate(DIR_VECTORS):
                nx, ny = x + dx, y + dy
                if not (0 <= nx < rows and 0 <= ny < cols) or seen[nx, ny] or not free[nx, ny]:
                    continue
                if forward:
                    blocked = costs[direction, x, y] == BLOCKED
                else:
                    blocked = costs[(direction + 2) % 4, nx, ny] == BLOCKED
                if blocked:
                    continue
                seen[nx, ny] = True
                visited += 1
                stack.append((nx, ny))
        return visited

    return bfs(True) == total and bfs(False) == total


def dump_gg(path, lane_class, costs, w_rotate=OK_WEIGHT, w_wait=OK_WEIGHT):
    rows, cols = lane_class.shape
    wall_flat = (lane_class == WALL).reshape(-1)
    with open(path, "w") as handle:
        handle.write("MAP_TYPE AUTO\nMAP_NAME lane_gg\nGUIDANCE_ENABLED 1\n")
        handle.write("GG\n")
        handle.write(f"{rows} {cols}\n")
        rotate_line = " ".join(str(int(v)) for v in np.where(wall_flat, 0, w_rotate))
        wait_line = " ".join(str(int(v)) for v in np.where(wall_flat, 0, w_wait))
        for direction in range(4):
            fw_plane = costs[direction].reshape(-1)
            fw_tokens = ["0" if wall else ("x" if v == BLOCKED else str(int(v)))
                         for v, wall in zip(fw_plane, wall_flat)]
            handle.write(" ".join(fw_tokens))
            handle.write("\n")
            handle.write(rotate_line)
            handle.write("\n")
            handle.write(rotate_line)
            handle.write("\n")
            handle.write(wait_line)
            handle.write("\n")


def road_segments(free, h_span, v_span, axis_ratio=2.0):
    """Разбивка карты на «дороги»: вертикальные/горизонтальные коридоры с
    однозначной осью (span-ratio >= N) и узлы-развязки (всё остальное свободное).
    Дороги = 4-связные компоненты клеток одной оси. Возвращает (labels, count):
    labels: -1 = стена, 0 = узел/развязка, 1..count = id дороги."""
    rows, cols = free.shape
    vertical = free & (v_span >= axis_ratio * h_span)
    horizontal = free & (h_span >= axis_ratio * v_span) & ~vertical
    labels = np.full((rows, cols), -1, dtype=np.int32)
    labels[free] = 0
    count = 0
    for axis_mask in (vertical, horizontal):
        for sx, sy in np.argwhere(axis_mask):
            if labels[sx, sy] != 0:
                continue
            count += 1
            stack = [(sx, sy)]
            labels[sx, sy] = count
            while stack:
                cx, cy = stack.pop()
                for dx, dy in DIR_VECTORS:
                    nx, ny = cx + dx, cy + dy
                    if (0 <= nx < rows and 0 <= ny < cols and axis_mask[nx, ny]
                            and labels[nx, ny] == 0):
                        labels[nx, ny] = count
                        stack.append((nx, ny))
    return labels, count


ROAD_PALETTE = ["#D85A30", "#639922", "#185FA5", "#7F77DD", "#C4405E", "#2AA198",
                "#B58900", "#6C71C4", "#859900", "#DC7B2E", "#268BD2", "#D33682",
                "#5DCAA5", "#A2743B", "#5B8F3C", "#9F4FD1"]


def plot_roads_zoom(road_labels, free, x0, y0, size_x, size_y, out_path, title, dpi=90):
    import matplotlib.colors as mcolors
    fragment = road_labels[x0:x0 + size_x, y0:y0 + size_y]
    color_grid = np.zeros((size_x, size_y, 3))
    node_rgb = mcolors.to_rgb("#DEDBD2")
    wall_rgb = mcolors.to_rgb("#2C2C2A")
    for gx in range(size_x):
        for gy in range(size_y):
            label = fragment[gx, gy]
            if label < 0:
                color_grid[gx, gy] = wall_rgb
            elif label == 0:
                color_grid[gx, gy] = node_rgb
            else:
                color_grid[gx, gy] = mcolors.to_rgb(ROAD_PALETTE[(label - 1) % len(ROAD_PALETTE)])
    fig, axis = plt.subplots(figsize=(size_y / 5 + 1.6, size_x / 5), dpi=dpi)
    axis.imshow(color_grid, interpolation="nearest")
    axis.set_xticks(np.arange(-0.5, size_y, 1), minor=True)
    axis.set_yticks(np.arange(-0.5, size_x, 1), minor=True)
    axis.grid(which="minor", color="#1B1B19", linewidth=0.45)
    axis.tick_params(which="both", bottom=False, left=False, labelbottom=False, labelleft=False)
    seen_labels = {}
    for gx in range(size_x):
        for gy in range(size_y):
            label = fragment[gx, gy]
            if label > 0:
                seen_labels.setdefault(label, []).append((gx, gy))
    for label, cells in seen_labels.items():
        centroid_x = sum(cell[0] for cell in cells) / len(cells)
        centroid_y = sum(cell[1] for cell in cells) / len(cells)
        axis.text(centroid_y, centroid_x, str(label), color="white", fontsize=11,
                  fontweight="bold", ha="center", va="center",
                  bbox=dict(facecolor="black", alpha=0.55, pad=1.2, edgecolor="none"))
    axis.set_title(title, fontsize=11)
    fig.tight_layout(pad=0.2)
    fig.savefig(out_path)
    plt.close(fig)


CLASS_COLORS = [
    "#2C2C2A",  # wall
    "#378ADD",  # wall-N (верхняя полоса)
    "#EF9F27",  # wall-S (нижняя полоса)
    "#5DCAA5",  # wall-E
    "#D4537E",  # wall-W
    "#F0E442",  # narrow (шир. 1, нейтрально)
    "#B4B2A9",  # open
    "#7F77DD",  # narrow-oneway
    "#F1EFE8",  # median (нейтральная осевая)
]

DIR_CLASS_COLORS = ["#2C2C2A", "#D85A30", "#639922", "#185FA5", "#7F77DD", "#F0E442", "#B4B2A9"]


def snapped_direction(flow_x, flow_y):
    angle = np.arctan2(flow_x, flow_y)
    snapped = np.round(angle / (math.pi / 2)).astype(int) % 4
    return snapped  # 0=E, 1=S(вниз), 2=W, 3=N


def direction_map(lane_class, flow_x, flow_y):
    snapped = snapped_direction(flow_x, flow_y)
    directed = (flow_x != 0.0) | (flow_y != 0.0)
    dir_map = np.zeros(lane_class.shape, dtype=np.uint8)
    dir_map[(lane_class != WALL) & ~directed] = 6
    dir_map[directed] = snapped[directed] + 1
    dir_map[(lane_class == NARROW) & ~directed] = 5
    return dir_map


def plot_global(array, colors, title, out_path, scale=1):
    cmap = ListedColormap(colors)
    fig, axis = plt.subplots(figsize=(array.shape[1] / 100 * scale, array.shape[0] / 100 * scale), dpi=100)
    axis.imshow(array, cmap=cmap, vmin=0, vmax=len(colors) - 1, interpolation="nearest")
    axis.set_title(title, fontsize=10)
    axis.axis("off")
    fig.tight_layout(pad=0.2)
    fig.savefig(out_path)
    plt.close(fig)


def plot_zoom_colors(lane_class, x0, y0, size_x, size_y, out_path, title):
    fragment = lane_class[x0:x0 + size_x, y0:y0 + size_y]
    cmap = ListedColormap(CLASS_COLORS)
    fig, axis = plt.subplots(figsize=(size_y / 6, size_x / 6), dpi=100)
    axis.imshow(fragment, cmap=cmap, vmin=0, vmax=len(CLASS_COLORS) - 1, interpolation="nearest")
    axis.set_title(title, fontsize=11)
    axis.set_xticks([])
    axis.set_yticks([])
    fig.tight_layout(pad=0.2)
    fig.savefig(out_path)
    plt.close(fig)


def _road_boundary_segments(fragment):
    segments = []
    size_x, size_y = fragment.shape
    for x in range(size_x):
        for y in range(size_y):
            here = int(fragment[x, y])
            if y + 1 < size_y:
                there = int(fragment[x, y + 1])
                if here != there and not (here < 0 and there < 0):
                    segments.append([(y + 0.5, x - 0.5), (y + 0.5, x + 0.5)])
            if x + 1 < size_x:
                there = int(fragment[x + 1, y])
                if here != there and not (here < 0 and there < 0):
                    segments.append([(y - 0.5, x + 0.5), (y + 0.5, x + 0.5)])
    return segments


def plot_zoom_dirs(lane_class, flow_x, flow_y, x0, y0, size_x, size_y, out_path, title, dpi=90,
                   road_labels=None):
    from matplotlib.collections import LineCollection
    dir_fragment = direction_map(lane_class, flow_x, flow_y)[x0:x0 + size_x, y0:y0 + size_y]
    cmap = ListedColormap(DIR_CLASS_COLORS)
    fig, axis = plt.subplots(figsize=(size_y / 5 + 1.6, size_x / 5), dpi=dpi)
    axis.imshow(dir_fragment, cmap=cmap, vmin=0, vmax=len(DIR_CLASS_COLORS) - 1, interpolation="nearest")
    axis.set_xticks(np.arange(-0.5, size_y, 1), minor=True)
    axis.set_yticks(np.arange(-0.5, size_x, 1), minor=True)
    axis.grid(which="minor", color="#1B1B19", linewidth=0.45)
    axis.tick_params(which="both", bottom=False, left=False, labelbottom=False, labelleft=False)
    ys, xs = np.meshgrid(np.arange(size_y), np.arange(size_x))
    fx = flow_x[x0:x0 + size_x, y0:y0 + size_y]
    fy = flow_y[x0:x0 + size_x, y0:y0 + size_y]
    mask = (fx != 0) | (fy != 0)
    axis.quiver(ys[mask], xs[mask], fy[mask], -fx[mask], color="white",
                scale=1.6, scale_units="xy", width=0.0035, headwidth=3.4)
    if road_labels is not None:
        road_fragment = road_labels[x0:x0 + size_x, y0:y0 + size_y]
        segments = _road_boundary_segments(road_fragment)
        axis.add_collection(LineCollection(segments, colors="#111111", linewidths=3.4))
        axis.add_collection(LineCollection(segments, colors="#FFE45C", linewidths=1.5))
        road_cells = {}
        for gx in range(size_x):
            for gy in range(size_y):
                label = int(road_fragment[gx, gy])
                if label > 0:
                    road_cells.setdefault(label, []).append((gx, gy))
        for label, cells in road_cells.items():
            centroid_x = sum(cell[0] for cell in cells) / len(cells)
            centroid_y = sum(cell[1] for cell in cells) / len(cells)
            axis.text(centroid_y, centroid_x, str(label), color="#FFE45C", fontsize=12,
                      fontweight="bold", ha="center", va="center",
                      bbox=dict(facecolor="black", alpha=0.65, pad=1.4, edgecolor="none"))
    from matplotlib.patches import Patch
    legend_items = [Patch(facecolor=DIR_CLASS_COLORS[1], label="E →"),
                    Patch(facecolor=DIR_CLASS_COLORS[2], label="S ↓"),
                    Patch(facecolor=DIR_CLASS_COLORS[3], label="W ←"),
                    Patch(facecolor=DIR_CLASS_COLORS[4], label="N ↑"),
                    Patch(facecolor=DIR_CLASS_COLORS[5], label="narrow"),
                    Patch(facecolor=DIR_CLASS_COLORS[6], label="нейтраль")]
    axis.legend(handles=legend_items, loc="upper left", bbox_to_anchor=(1.005, 1.0),
                fontsize=9, framealpha=0.95)
    axis.set_title(title, fontsize=11)
    fig.tight_layout(pad=0.2)
    fig.savefig(out_path)
    plt.close(fig)


def plot_zoom_weights(lane_class, costs, x0, y0, size_x, size_y, out_path):
    cmap = ListedColormap(["#2C2C2A", "#97C459", "#E24B4A", "#501313"])
    fig, axes = plt.subplots(1, 4, figsize=(size_y / 8 * 4, size_x / 8), dpi=100)
    for direction, axis in enumerate(axes):
        fragment = costs[direction, x0:x0 + size_x, y0:y0 + size_y]
        wall_fragment = lane_class[x0:x0 + size_x, y0:y0 + size_y] == WALL
        coded = np.zeros(fragment.shape, dtype=np.uint8)
        coded[fragment == OK_WEIGHT] = 1
        coded[fragment > OK_WEIGHT] = 2
        coded[(fragment == BLOCKED) & ~wall_fragment] = 3
        axis.imshow(coded, cmap=cmap, vmin=0, vmax=3, interpolation="nearest")
        axis.set_title(f"FW {DIR_NAMES[direction]}: {OK_WEIGHT} ok / против", fontsize=10)
        axis.set_xticks([])
        axis.set_yticks([])
    fig.tight_layout(pad=0.3)
    fig.savefig(out_path)
    plt.close(fig)


def build_variant(free, args):
    """Полный расчёт варианта: (lane_class, flow_x, flow_y, costs, инфо-строки)."""
    info = []
    flow_in = getattr(args, "flow_in", None)
    dist, wall_dx, wall_dy, src_x, src_y = nearest_wall_transform(free)
    labels, label_count = wall_components(free)
    chirality = component_chirality(label_count, args.chirality, args.seed, args.flip_prob)
    chirality_at_cell = chirality[labels[src_x, src_y]].astype(np.float64)
    if args.chirality == "random":
        info.append(f"хиральность: {label_count} wall-компонент, левосторонних "
                    f"{int((chirality < 0).sum())} (seed={args.seed}, p={args.flip_prob})")

    h_span, v_span = span_widths(free)
    if args.narrow_mode == "oneway":
        narrow_component, narrow_directions = detect_narrow_passages(
            free, h_span, v_span, args.narrow_span, args.narrow_dir, args.seed)
        info.append(f"узких проходов (min-span<={args.narrow_span}): {len(narrow_directions)} компонент,"
                    f" {int((narrow_component >= 0).sum())} клеток, dir={args.narrow_dir}")
    else:
        narrow_component = np.full(free.shape, -1, dtype=np.int32)
        narrow_directions = []

    open_radius = args.open_radius if args.open_mode != "voronoi" else 10.0 ** 9
    lane_class = classify(free, dist, wall_dx, wall_dy, open_radius, narrow_component)
    if args.median_neutral:
        median_cells = mark_median(lane_class, wall_dx, wall_dy)
        info.append(f"median-neutral: {median_cells} клеток осевой линии нейтрализовано")
    open_field = None
    if args.open_mode in ("snake", "vortex"):
        open_field = open_flow_field(free.shape, args.open_mode, args.seed, args.vortex_count)
        info.append(f"open-mode {args.open_mode}: открытые зоны направлены"
                    + (f" ({args.vortex_count} вихрей)" if args.open_mode == "vortex" else ""))
    field_mode = "manual" if flow_in else getattr(args, "field_mode", "cardinal")
    if flow_in:
        flow_x, flow_y = read_flow_field(flow_in, free)
        info.append(f"flow-in: поле из {flow_in} (ручная правка — закон, автофиксы выключены)")
    elif field_mode == "roadlane":
        flow_x, flow_y, roadlane_stats = build_roadlane_field(
            free, h_span, v_span, chirality_at_cell, getattr(args, "axis_ratio", 2.0))
        info.append("roadlane: " + ", ".join(f"{key}={value}" for key, value in roadlane_stats.items()))
    else:
        flow_x, flow_y = flow_vectors(lane_class, wall_dx, wall_dy, chirality_at_cell,
                                      narrow_component, narrow_directions, open_field)
    flow_smooth = getattr(args, "flow_smooth", 0)
    if flow_smooth > 0:
        flow_x, flow_y = smooth_flow(flow_x, flow_y, free, flow_smooth)
        info.append(f"flow-smooth: радиус {flow_smooth} (дуги в поворотах на всю ширину)")
    if field_mode in ("cardinal", "snap"):
        if field_mode == "cardinal":
            axis_ratio = getattr(args, "axis_ratio", 2.0)
            if axis_ratio > 0:
                vertical_cells, horizontal_cells = corridor_axis_flow(
                    lane_class, free, h_span, v_span, chirality_at_cell, flow_x, flow_y, axis_ratio)
                info.append(f"осевая реконструкция коридоров: {vertical_cells} верт. + {horizontal_cells} гориз. клеток"
                            f" (ratio {axis_ratio:g})")
        flow_x, flow_y = snap_flow_to_cardinal(flow_x, flow_y)
    if field_mode == "cardinal":
        redirected_total = 0
        discipline_total = 0
        for _ in range(8):
            redirected = redirect_head_on_feeders(flow_x, flow_y, free)
            disciplined = smooth_perpendicular_rogues(flow_x, flow_y, free)
            redirected_total += redirected
            discipline_total += disciplined
            if redirected == 0 and disciplined == 0:
                break
        if redirected_total or discipline_total:
            info.append(f"дисциплина полос: anti-head-on {redirected_total}, rogue/cross-dump {discipline_total} клеток")
    soft_mask = np.zeros(free.shape, dtype=bool)
    if field_mode in ("manual", "roadlane"):
        construction_violations = validate_flow_field(flow_x, flow_y, free)
        info.append(f"валидация поля {field_mode} (report-only, не чиню): "
                    + ", ".join(f"{key}={value}" for key, value in construction_violations.items()))
    spot_neutralize = getattr(args, "spot_neutralize", True) and field_mode not in ("manual", "roadlane")
    if spot_neutralize:
        spot_halo = getattr(args, "spot_halo", 0)
        if spot_halo > 0:
            neutralized = neutralize_residual_violations(flow_x, flow_y, free, spot_halo)
            if neutralized:
                info.append(f"точечно нейтрализовано клеток с нарушениями: {neutralized} (halo {spot_halo})")
        else:
            pre_violations = validate_flow_field(flow_x, flow_y, free)
            info.append("нарушений до покраски: " + ", ".join(f"{key}={value}" for key, value in pre_violations.items()))
            repainted, neutralized = repaint_violation_cells(flow_x, flow_y, free)
            pockets = repaint_perpendicular_pockets(flow_x, flow_y, free)
            axis_aligned = axis_align_anomalies(lane_class, free, h_span, v_span,
                                                chirality_at_cell, flow_x, flow_y)
            road_labels_internal, _ = road_segments(free, h_span, v_span)
            rotary_min_node = getattr(args, "rotary_min_node", 0)
            rotary_painted = 0
            if rotary_min_node > 0:
                rotary_painted = comb_junction_rotaries(flow_x, flow_y, free, road_labels_internal,
                                                        rotary_min_node)
            node_filled, node_soft = resolve_nodes_from_roads(flow_x, flow_y, free,
                                                              road_labels_internal)
            filled, _ = fill_undirected_lane_cells(flow_x, flow_y, free, lane_class)
            cleanup_repainted, cleanup_neutralized = repaint_violation_cells(flow_x, flow_y, free)
            for _ in range(8):
                filled_more, _ = fill_undirected_lane_cells(flow_x, flow_y, free, lane_class)
                if filled_more == 0:
                    break
                filled += filled_more
                extra_repainted, _ = repaint_violation_cells(flow_x, flow_y, free)
                cleanup_repainted += extra_repainted
            final_filled, _ = fill_undirected_lane_cells(flow_x, flow_y, free, lane_class,
                                                         allow_rogue=True)
            filled += final_filled
            final_neutralized = neutralize_residual_violations(flow_x, flow_y, free)
            soft_painted, soft_mask = paint_soft_boxes(flow_x, flow_y, free, lane_class)
            directed_final = (flow_x != 0.0) | (flow_y != 0.0)
            lane_mask = (lane_class >= LANE_WALL_N) & (lane_class <= LANE_WALL_W)
            grey_final = int((lane_mask & ~directed_final).sum())
            orphans = count_orphan_cells(flow_x, flow_y, free)
            info.append(f"покраска: нарушителей {repainted}+{cleanup_repainted}, перпендикулярных карманов {pockets},"
                        f" осевое выравнивание аномалий {axis_aligned}, node-resolve {node_filled},"
                        f" серых залито {filled} (из них {final_filled} переходников), SOFT-боксов {soft_painted},"
                        f" серых осталось {grey_final}, сирот {orphans}")
        validation_flow_x = np.where(soft_mask, 0.0, flow_x)
        validation_flow_y = np.where(soft_mask, 0.0, flow_y)
        violations = validate_flow_field(validation_flow_x, validation_flow_y, free)
        info.append("валидация поля (по снап-виду, SOFT-боксы вне зачёта): "
                    + ", ".join(f"{key}={value}" for key, value in violations.items())
                    + " (left_feed информационный: жёсткий запрет геометрически невыполним на T-развязках)")
        hard_violations = {key: value for key, value in violations.items()
                           if key in ("head_on", "cross_dump", "wall_feed")}
        if any(hard_violations.values()):
            raise AssertionError(f"валидация полосного поля провалена: {hard_violations}")
    w_against = getattr(args, "w_against", PENALTY_WEIGHT)
    narrow_against = getattr(args, "narrow_against", None)
    weights = {
        "along": getattr(args, "w_along", OK_WEIGHT),
        "cross": getattr(args, "w_cross", OK_WEIGHT),
        "against": w_against,
        "neutral": getattr(args, "w_neutral", OK_WEIGHT),
        "narrow_against": w_against if narrow_against is None else narrow_against,
    }
    if set(weights.values()) != {OK_WEIGHT, PENALTY_WEIGHT} and set(weights.values()) != {OK_WEIGHT}:
        info.append("веса: " + ", ".join(f"{k}={v}" for k, v in weights.items()))
    costs = build_weights(lane_class, flow_x, flow_y, weights,
                          getattr(args, "align_threshold", ALIGN_THRESHOLD))
    if soft_mask.any():
        for direction in range(4):
            costs[direction][soft_mask] = weights["neutral"]
    if getattr(args, "outward_cross_block", False):
        membrane_blocks = outward_cross_blocks(costs, flow_x, flow_y, free, wall_dx, wall_dy, soft_mask)
        info.append(f"outward-мембрана: заблокировано {membrane_blocks} cross-рёбер от стены к осевой")
    if getattr(args, "solid_median", False):
        median_blocks = solid_median_blocks(costs, flow_x, flow_y, free)
        if median_blocks:
            info.append(f"solid-median: заблокировано {median_blocks} cross-рёбер в сторону встречной ленты")
    left_feed_penalty = getattr(args, "left_feed_penalty", 0)
    if left_feed_penalty > 0:
        penalized = left_feed_penalty_pass(costs, flow_x, flow_y, free, left_feed_penalty)
        info.append(f"left-feed-penalty {left_feed_penalty}: подорожало {penalized} рёбер левых вливаний")
    blocked_on_free = (costs == BLOCKED) & (lane_class != WALL)[None]
    if blocked_on_free.any():
        fallback = getattr(args, "against_fallback", PENALTY_WEIGHT)
        repaired = repair_directed_connectivity(free, costs, fallback)
        if repaired:
            info.append(f"repair-связности: разблокировано {repaired} рёбер fallback-весом {fallback}")
    for brake_spec in getattr(args, "brake", None) or []:
        x0, y0, x1, y1, dir_name, brake_weight = brake_spec.split(",")
        direction = DIR_NAMES.index(dir_name)
        region = costs[direction, int(x0):int(x1), int(y0):int(y1)]
        braked_cells = int((region == OK_WEIGHT).sum())
        region[region == OK_WEIGHT] = int(brake_weight)
        info.append(f"brake: {dir_name}-along в ({x0},{y0})..({x1},{y1}) — {braked_cells} клеток, вес {brake_weight}")
    return lane_class, flow_x, flow_y, costs, info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", default="example_problems/game.domain/maps/orz900d.map")
    parser.add_argument("--out", default=None, help="default: gg_viz/<map-basename>_lanes")
    parser.add_argument("--open-radius", type=float, default=8.0)
    parser.add_argument("--open-mode", choices=["neutral", "voronoi", "snake", "vortex"], default="neutral",
                        help="открытые зоны: нейтраль | дотянуть полосы до упора | snake по рядам | K вихрей от seed")
    parser.add_argument("--vortex-count", type=int, default=4)
    parser.add_argument("--chirality", choices=["right", "left", "random"], default="right",
                        help="направление обхода препятствий; random — своё на каждое здание")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--flip-prob", type=float, default=0.5,
                        help="вероятность левосторонней хиральности здания при --chirality random")
    parser.add_argument("--median-neutral", action="store_true",
                        help="нейтрализовать осевую линию улиц (стык встречных полос)")
    parser.add_argument("--narrow-mode", choices=["twolane", "oneway"], default="twolane",
                        help="twolane: узкие как все (правостороннее); oneway: узкие проходы целиком в одну сторону")
    parser.add_argument("--narrow-span", type=int, default=4,
                        help="проход считается узким при min-span <= N (для oneway)")
    parser.add_argument("--narrow-against", type=int, default=None,
                        help="вес против потока в узких oneway-проходах (default = --w-against); 0 = полный блок ('x' в дампе)")
    parser.add_argument("--against-fallback", type=int, default=PENALTY_WEIGHT,
                        help="вес, которым repair-pass разблокирует ловушечные 'x'-рёбра до сильной связности")
    parser.add_argument("--flow-smooth", type=int, default=0,
                        help="радиус маскированного сглаживания поля потока (0 = выкл); растягивает повороты дугами")
    parser.add_argument("--brake", action="append", default=[],
                        help="точечное торможение горячей полосы: x0,y0,x1,y1,DIR,вес — along-клетки (вес 1) "
                             "направления DIR внутри прямоугольника получают вес (можно несколько раз)")
    parser.add_argument("--axis-ratio", type=float, default=2.0,
                        help="осевая реконструкция коридоров: полосы по половинам сечения там, где "
                             "ось прохода однозначна (span-ratio >= N); 0 = выкл (чистый nearest-wall)")
    parser.add_argument("--solid-median", action="store_true",
                        help="сплошная разделительная: 'x' на cross-шаг во встречную ленту "
                             "(на orz ОПРОВЕРГНУТО бенчем: душит поиск, build_rejected ×3)")
    parser.add_argument("--field-mode", choices=["cardinal", "snap", "diagonal", "roadlane"],
                        default="cardinal",
                        help="cardinal: снап+осевая+дисциплина; snap: снап+точечные фиксы; diagonal: "
                             "исходное voronoi-поле; roadlane: детерминированная разметка от дорог "
                             "(двухполоска по сечению + дивертеры шва + карманы внутрь + узлы BFS-ом)")
    parser.add_argument("--no-spot-neutralize", dest="spot_neutralize", action="store_false",
                        help="выключить точечную нейтрализацию клеток с нарушениями валидатора")
    parser.add_argument("--spot-halo", type=int, default=0,
                        help="нейтрализовать также соседей нарушителя в chebyshev-радиусе N")
    parser.add_argument("--left-feed-penalty", type=int, default=0,
                        help="вес along-ребра, вливающегося в лево-поворотный поток (0 = выкл; "
                             "жёсткий запрет невыполним — T-развязки требуют левых вливаний)")
    parser.add_argument("--outward-cross-block", action="store_true",
                        help="асимметричная мембрана: блок cross-ребра ОТ ближайшей стены (к осевой) — "
                             "кардинальный аналог того, что диагонали давали случайно")
    parser.add_argument("--rotary-min-node", type=int, default=0,
                        help="кольцевая покраска узлов-развязок от N клеток (0 = выкл)")
    parser.add_argument("--flow-out", default=None,
                        help="экспорт поля направлений в компактный .flow для gg_editor.html")
    parser.add_argument("--flow-in", default=None,
                        help="собрать GG из ручного .flow (правка = закон: автофиксы выключены, "
                             "валидация report-only)")
    parser.add_argument("--narrow-dir", choices=["snake", "random"], default="snake",
                        help="направление oneway-проходов: snake по чётности или случайное от seed")
    parser.add_argument("--w-along", type=int, default=OK_WEIGHT,
                        help="FW по потоку")
    parser.add_argument("--w-cross", type=int, default=OK_WEIGHT,
                        help="FW поперёк потока (|dot| <= порога); 0 = блок")
    parser.add_argument("--w-against", type=int, default=PENALTY_WEIGHT,
                        help="FW против потока; 0 = блок")
    parser.add_argument("--w-neutral", type=int, default=OK_WEIGHT,
                        help="FW в ненаправленных клетках")
    parser.add_argument("--w-rotate", type=int, default=OK_WEIGHT,
                        help="вес CR/CCR (повороты) во всех свободных клетках")
    parser.add_argument("--w-wait", type=int, default=OK_WEIGHT,
                        help="вес WAIT во всех свободных клетках (для HM no-op, читается op_weight/default-планером)")
    parser.add_argument("--align-threshold", type=float, default=ALIGN_THRESHOLD,
                        help="порог dot: |dot|<=t — «поперёк», dot<-t — «против»")
    parser.add_argument("--tag", default=None,
                        help="суффикс имён выходных файлов; default собирается из параметров")
    parser.add_argument("--zoom", action="append", default=[],
                        help="фрагмент x0,y0,size_x,size_y (можно несколько)")
    parser.add_argument("--zoom-dpi", type=int, default=90,
                        help="dpi зум-рендера направлений (150-200 = высокое качество)")
    args = parser.parse_args()

    map_base = os.path.splitext(os.path.basename(args.map))[0]
    out_dir = args.out or os.path.join("gg_viz", f"{map_base}_lanes")
    os.makedirs(out_dir, exist_ok=True)
    free = load_map(args.map)
    rows, cols = free.shape

    if args.tag is not None:
        tag = f"_{args.tag}" if args.tag else ""
    else:
        parts = []
        if args.chirality != "right":
            parts.append(f"{args.chirality}{args.seed if args.chirality == 'random' else ''}")
        if args.median_neutral:
            parts.append("median")
        if args.narrow_mode == "oneway":
            parts.append(f"oneway{'R' + str(args.seed) if args.narrow_dir == 'random' else ''}")
        if args.open_mode != "neutral":
            parts.append(args.open_mode + (str(args.vortex_count) + "s" + str(args.seed) if args.open_mode == "vortex" else ""))
        weight_defaults = (OK_WEIGHT, OK_WEIGHT, PENALTY_WEIGHT, OK_WEIGHT)
        if (args.w_along, args.w_cross, args.w_against, args.w_neutral) != weight_defaults:
            parts.append(f"wA{args.w_along}C{args.w_cross}X{args.w_against}N{args.w_neutral}")
        if args.narrow_against is not None:
            parts.append(f"nx{args.narrow_against}")
        if (args.w_rotate, args.w_wait) != (OK_WEIGHT, OK_WEIGHT):
            parts.append(f"rot{args.w_rotate}wait{args.w_wait}")
        if args.align_threshold != ALIGN_THRESHOLD:
            parts.append(f"t{args.align_threshold:g}")
        tag = ("_" + "-".join(parts)) if parts else ""

    print(f"map {map_base} {rows}x{cols}, free={int(free.sum())}, tag='{tag or 'default'}'")
    lane_class, flow_x, flow_y, costs, info = build_variant(free, args)
    for line in info:
        print(" ", line)

    counts = collections.Counter(lane_class[free].tolist())
    total_free = int(free.sum())
    print("классы клеток:")
    for class_id, count in sorted(counts.items()):
        print(f"  {CLASS_NAMES[class_id]:11s} {count:7d} ({100.0 * count / total_free:5.1f}%)")

    snapped = snapped_direction(flow_x, flow_y)
    directed_mask = (flow_x != 0.0) | (flow_y != 0.0)
    dir_counts = collections.Counter(snapped[directed_mask].tolist())
    print("направления потока (по направленным клеткам):")
    for direction in range(4):
        count = dir_counts.get(direction, 0)
        print(f"  {DIR_NAMES[direction]}: {count} ({100.0 * count / max(1, int(directed_mask.sum())):5.1f}%)")

    blocked_free = (costs == BLOCKED) & (lane_class != WALL)[None]
    if blocked_free.any():
        verdict = directed_strongly_connected(free, costs)
        print("directed-связность при блоках:", "OK, сильно связно" if verdict else "ЕСТЬ ЛОВУШКИ — блок опасен")

    plot_global(lane_class, CLASS_COLORS, f"Стадия 1: цвет полосы ({map_base}{tag})",
                os.path.join(out_dir, f"stage1_colors_global{tag}.png"))
    plot_global(direction_map(lane_class, flow_x, flow_y), DIR_CLASS_COLORS,
                f"Стадия 2: направление потока ({map_base}{tag})",
                os.path.join(out_dir, f"stage2_dirs_global{tag}.png"))

    road_h_span, road_v_span = span_widths(free)
    road_labels, road_count = road_segments(free, road_h_span, road_v_span)
    print(f"дорог (осевых коридоров): {road_count}, узловых клеток: {int((road_labels == 0).sum())}")

    zooms = args.zoom or ["330,700,60,90"]
    for index, zoom in enumerate(zooms):
        x0, y0, size_x, size_y = (int(v) for v in zoom.split(","))
        suffix = f"{tag}_z{index}" if len(zooms) > 1 else tag
        plot_zoom_colors(lane_class, x0, y0, size_x, size_y,
                         os.path.join(out_dir, f"stage1_colors_zoom{suffix}.png"),
                         f"Полосы, фрагмент ({x0},{y0})+{size_x}x{size_y}")
        plot_zoom_dirs(lane_class, flow_x, flow_y, x0, y0, size_x, size_y,
                       os.path.join(out_dir, f"stage2_dirs_zoom{suffix}.png"),
                       f"Направления, фрагмент ({x0},{y0})+{size_x}x{size_y}",
                       dpi=args.zoom_dpi, road_labels=road_labels)
        plot_zoom_weights(lane_class, costs, x0, y0, size_x, size_y,
                          os.path.join(out_dir, f"stage3_weights_zoom{suffix}.png"))
        plot_roads_zoom(road_labels, free, x0, y0, size_x, size_y,
                        os.path.join(out_dir, f"stage4_roads_zoom{suffix}.png"),
                        f"Дороги (id) и узлы, фрагмент ({x0},{y0})+{size_x}x{size_y}",
                        dpi=args.zoom_dpi)

    dump_gg(os.path.join(out_dir, f"{map_base}_lanes{tag}.txt"), lane_class, costs,
            args.w_rotate, args.w_wait)
    if args.flow_out:
        write_flow_field(args.flow_out, free, flow_x, flow_y)
        print(f"flow-поле для gg_editor.html: {args.flow_out}")
    print(f"готово: PNG и GG-дамп в {out_dir}/ (tag '{tag}')")


if __name__ == "__main__":
    main()
