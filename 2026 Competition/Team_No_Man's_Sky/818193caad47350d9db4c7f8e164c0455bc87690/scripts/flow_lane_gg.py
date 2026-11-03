#!/usr/bin/env python3
"""
Generate a strict one-way "flow-lane" Graph Guidance for the warehouse map and a
companion .flow, ready to open in scripts/gg_editor.html.

The flow constraints are applied ONLY inside the rectangular shelf field (the
inner warehouse zone the C++ build_warehouse_layout carves out: H_TUNNEL /
V_TUNNEL / CROSS cells between field_top..field_bottom and the left/right
highways). The perimeter — highways, docks (BAY), pockets, open rows — stays
neutral and bidirectional, so it works as the return loop and the directed graph
stays strongly connected.

Rules inside the field (C++ graph[pos][dir][action], dir 0=E/1=S/2=W/3=N,
action 0=Forward/1=RotateCW/2=RotateCCW/3=Wait, "x"=BLOCKED_WEIGHT):
  * Forward is allowed only along the aisle flow; moving against it into a free
    neighbour is BLOCKED ("x").
  * Rotation is directional — a turn is allowed only if it brings the orientation
    closer to an along-flow exit; a turn away from every exit is BLOCKED.
  * Junctions (CROSS = the 3/4-free-neighbour crossings of an aisle and a tunnel)
    keep both along-flow exits open and block the two against-flow ones.

Flow direction mirrors the C++ set_warehouse: horizontal corridors alternate
East/West by corridor index, vertical tunnels alternate South/North by tunnel
index (a snake, so adjacent lanes run opposite ways).

Usage:
  python3 scripts/flow_lane_gg.py \
      [--map example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map] \
      [--out-dir gg_viz/warehouse]
"""
from __future__ import annotations

import argparse
import collections
import os

EAST, SOUTH, WEST, NORTH = 0, 1, 2, 3
DELTA = {EAST: (0, 1), SOUTH: (1, 0), WEST: (0, -1), NORTH: (-1, 0)}
ARROW = {EAST: ">", SOUTH: "v", WEST: "<", NORTH: "^"}

SHELF_ROW_MIN_WALL_FRACTION = 0.6
HIGHWAY_ROW_MAX_WALL_FRACTION = 0.1
HIGHWAY_COL_MAX_WALL_FRACTION = 0.05
VTUNNEL_MIN_FREE_FRACTION = 0.9

OK_WEIGHT = 10
PENALTY_WEIGHT = 100      # against-flow ВНЕ склада (периметр): штраф вместо блока
ROTATE_WEIGHT = 10
WAIT_WEIGHT = 1
BLOCKED = "x"

WALL, OPEN, H_TUNNEL, V_TUNNEL, CROSS, BAY, HIGHWAY_H, HIGHWAY_V, POCKET = range(9)


def rotation_distance(a: int, b: int) -> int:
    diff = (a - b) % 4
    return min(diff, 4 - diff)


def load_map(path: str) -> list[str]:
    raw = open(path).read().splitlines()
    for index, line in enumerate(raw):
        if line.strip() == "map":
            return raw[index + 1:]
    return raw[4:]


class WarehouseLayout:
    """Python port of build_warehouse_layout (solution/src/environment/graph_guidance.cpp)."""

    def __init__(self, grid: list[str]):
        self.rows = len(grid)
        self.cols = max(len(row) for row in grid)
        self.grid = grid
        self.zone = [WALL] * (self.rows * self.cols)
        self.corridor_index_by_row = [-1] * self.rows
        self.vtunnel_index_by_col = [-1] * self.cols
        self.recognized = False
        self._build()

    def is_wall(self, x: int, y: int) -> bool:
        return not (0 <= x < self.rows and 0 <= y < self.cols
                    and y < len(self.grid[x]) and self.grid[x][y] == ".")

    def _build(self) -> None:
        rows, cols = self.rows, self.cols
        wall_count_by_row = [sum(self.is_wall(x, y) for y in range(cols)) for x in range(rows)]

        is_shelf_row = [wall_count_by_row[x] > cols * SHELF_ROW_MIN_WALL_FRACTION for x in range(rows)]
        shelf_rows = [x for x in range(rows) if is_shelf_row[x]]
        if not shelf_rows:
            return
        field_top, field_bottom = shelf_rows[0], shelf_rows[-1]
        if field_top == field_bottom:
            return

        corridor_count = 0
        for x in range(field_top, field_bottom + 1):
            if not is_shelf_row[x]:
                self.corridor_index_by_row[x] = corridor_count
                corridor_count += 1
        if corridor_count == 0:
            return

        def is_highway_row(x: int) -> bool:
            return wall_count_by_row[x] < cols * HIGHWAY_ROW_MAX_WALL_FRACTION

        hw_top_first = field_top
        while hw_top_first > 0 and is_highway_row(hw_top_first - 1):
            hw_top_first -= 1
        hw_bottom_last = field_bottom
        while hw_bottom_last + 1 < rows and is_highway_row(hw_bottom_last + 1):
            hw_bottom_last += 1

        field_height = field_bottom - field_top + 1
        field_wall_by_col = [sum(self.is_wall(x, y) for x in range(field_top, field_bottom + 1))
                             for y in range(cols)]

        def is_open_col(y: int) -> bool:
            return field_wall_by_col[y] < field_height * HIGHWAY_COL_MAX_WALL_FRACTION

        hw_left_first = 0
        while hw_left_first < cols and not is_open_col(hw_left_first):
            hw_left_first += 1
        hw_left_last = hw_left_first
        while hw_left_last + 1 < cols and is_open_col(hw_left_last + 1):
            hw_left_last += 1
        hw_right_last = cols - 1
        while hw_right_last >= 0 and not is_open_col(hw_right_last):
            hw_right_last -= 1
        hw_right_first = hw_right_last
        while hw_right_first - 1 >= 0 and is_open_col(hw_right_first - 1):
            hw_right_first -= 1
        if hw_left_first >= cols or hw_right_last < 0 or hw_left_last >= hw_right_first:
            return

        shelf_row_count = field_height - corridor_count
        vtunnel_count = 0
        for y in range(hw_left_last + 1, hw_right_first):
            free_in_shelf_rows = sum(1 for x in range(field_top, field_bottom + 1)
                                     if is_shelf_row[x] and not self.is_wall(x, y))
            if free_in_shelf_rows > shelf_row_count * VTUNNEL_MIN_FREE_FRACTION:
                self.vtunnel_index_by_col[y] = vtunnel_count
                vtunnel_count += 1
        if vtunnel_count == 0:
            return

        for x in range(rows):
            for y in range(cols):
                if self.is_wall(x, y):
                    continue
                if x < hw_top_first or x > hw_bottom_last:
                    zone = BAY
                elif x < field_top or x > field_bottom:
                    zone = HIGHWAY_H
                elif y < hw_left_first or y > hw_right_last:
                    zone = POCKET
                elif y <= hw_left_last or y >= hw_right_first:
                    zone = HIGHWAY_V
                else:
                    wall_north = self.is_wall(x - 1, y)
                    wall_south = self.is_wall(x + 1, y)
                    wall_west = self.is_wall(x, y - 1)
                    wall_east = self.is_wall(x, y + 1)
                    free_sides = (not wall_north) + (not wall_south) + (not wall_west) + (not wall_east)
                    wall_diagonals = (self.is_wall(x - 1, y - 1) + self.is_wall(x - 1, y + 1)
                                      + self.is_wall(x + 1, y - 1) + self.is_wall(x + 1, y + 1))
                    zone = OPEN
                    if wall_north and wall_south:
                        zone = H_TUNNEL
                    elif wall_west and wall_east:
                        zone = V_TUNNEL
                    elif free_sides >= 3 and wall_diagonals >= 2:
                        zone = CROSS
                self.zone[x * cols + y] = zone

        self.recognized = True

    def corridor_flow(self, x: int) -> int | None:
        index = self.corridor_index_by_row[x]
        if index < 0:
            return None
        return WEST if index % 2 == 0 else EAST

    def vtunnel_flow(self, y: int) -> int | None:
        index = self.vtunnel_index_by_col[y]
        if index < 0:
            return None
        return NORTH if index % 2 == 0 else SOUTH

    # Чередующиеся полосы для периметра (highway/bay/pocket): мягкий one-way.
    def row_lane_flow(self, x: int) -> int:
        return EAST if x % 2 == 1 else WEST

    def col_lane_flow(self, y: int) -> int:
        return SOUTH if y % 2 == 1 else NORTH


INNER_ZONES = {H_TUNNEL, V_TUNNEL, CROSS, OPEN}          # внутри склада → жёсткий блок
PERIMETER_ZONES = {BAY, HIGHWAY_H, HIGHWAY_V, POCKET}   # вне склада → штраф


def build_flow_lane_gg(layout: WarehouseLayout):
    rows, cols = layout.rows, layout.cols
    weights = [[[0, 0, 0, 0] for _ in range(4)] for _ in range(rows * cols)]
    flow_arrows = [["#"] * cols for _ in range(rows)]

    for x in range(rows):
        for y in range(cols):
            zone = layout.zone[x * cols + y]
            if zone == WALL:
                continue
            free_dirs = [d for d in (EAST, SOUTH, WEST, NORTH)
                         if not layout.is_wall(x + DELTA[d][0], y + DELTA[d][1])]
            cell = x * cols + y

            # Поток зоны: внутри — corridor/vtunnel (аисле-aware), на периметре —
            # чередующиеся полосы. against-вес: внутри BLOCKED, снаружи PENALTY.
            horizontal_dir: int | None = None
            vertical_dir: int | None = None
            if zone in (H_TUNNEL, CROSS):
                horizontal_dir = layout.corridor_flow(x)
            if zone in (V_TUNNEL, CROSS):
                vertical_dir = layout.vtunnel_flow(y)
            if zone in PERIMETER_ZONES or zone == OPEN:
                horizontal_dir = layout.row_lane_flow(x)
                vertical_dir = layout.col_lane_flow(y)
            against_weight = BLOCKED if zone in INNER_ZONES else PENALTY_WEIGHT

            along_exits: list[int] = []
            if horizontal_dir is not None and horizontal_dir in free_dirs:
                along_exits.append(horizontal_dir)
            if vertical_dir is not None and vertical_dir in free_dirs:
                along_exits.append(vertical_dir)

            neutral = not along_exits
            for direction in (EAST, SOUTH, WEST, NORTH):
                neighbour_free = direction in free_dirs
                if neutral or not neighbour_free or direction in along_exits:
                    forward = OK_WEIGHT
                else:
                    forward = against_weight

                if neutral:
                    rotate_cw = rotate_ccw = ROTATE_WEIGHT
                else:
                    current_gap = min(rotation_distance(direction, e) for e in along_exits)
                    cw_gap = min(rotation_distance((direction + 1) % 4, e) for e in along_exits)
                    ccw_gap = min(rotation_distance((direction + 3) % 4, e) for e in along_exits)
                    rotate_cw = against_weight if cw_gap > current_gap else ROTATE_WEIGHT
                    rotate_ccw = against_weight if ccw_gap > current_gap else ROTATE_WEIGHT

                weights[cell][direction] = [forward, rotate_cw, rotate_ccw, WAIT_WEIGHT]

            if along_exits:
                flow_arrows[x][y] = ARROW[along_exits[0]]
            else:
                flow_arrows[x][y] = "."

    return weights, flow_arrows


def strongly_connected(layout: WarehouseLayout, weights) -> tuple[bool, int, int, int]:
    rows, cols = layout.rows, layout.cols
    free_cells = [x * cols + y for x in range(rows) for y in range(cols) if not layout.is_wall(x, y)]
    free_set = set(free_cells)
    forward_adj = collections.defaultdict(list)
    reverse_adj = collections.defaultdict(list)
    for cell in free_cells:
        x, y = divmod(cell, cols)
        for d, (dx, dy) in DELTA.items():
            neighbour = (x + dx) * cols + (y + dy)
            if neighbour in free_set and weights[cell][d][0] != BLOCKED:
                forward_adj[cell].append(neighbour)
                reverse_adj[neighbour].append(cell)

    def reachable(start: int, graph) -> int:
        seen = {start}
        stack = [start]
        while stack:
            for nxt in graph[stack.pop()]:
                if nxt not in seen:
                    seen.add(nxt)
                    stack.append(nxt)
        return len(seen)

    start = free_cells[0]
    forward = reachable(start, forward_adj)
    backward = reachable(start, reverse_adj)
    total = len(free_cells)
    return forward == total == backward, forward, backward, total


def write_gg_txt(path, map_name, layout, weights) -> None:
    rows, cols = layout.rows, layout.cols
    with open(path, "w") as out:
        out.write("MAP_TYPE WAREHOUSE\n")
        out.write(f"MAP_NAME {map_name}\n")
        out.write("GUIDANCE_ENABLED 1\n")
        out.write(f"ROWS {rows}\n")
        out.write(f"COLS {cols}\n")
        out.write("MAP_GRID\n")
        for x in range(rows):
            out.write("".join("@" if layout.is_wall(x, y) else "." for y in range(cols)))
            out.write("\n")
        out.write("GG\n")
        out.write(f"{rows} {cols}\n")
        for direction in range(4):
            for action in range(4):
                out.write(" ".join(str(weights[cell][direction][action]) for cell in range(rows * cols)))
                out.write("\n")


def write_flow(path, rows, cols, flow_arrows) -> None:
    with open(path, "w") as out:
        out.write(f"{rows} {cols}\n")
        for x in range(rows):
            out.write("".join(flow_arrows[x]))
            out.write("\n")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", default="example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map")
    parser.add_argument("--out-dir", default="gg_viz/warehouse")
    args = parser.parse_args()

    grid = load_map(args.map)
    layout = WarehouseLayout(grid)
    if not layout.recognized:
        raise SystemExit("warehouse layout not recognized")
    weights, flow_arrows = build_flow_lane_gg(layout)

    zone_names = {WALL: "wall", OPEN: "open", H_TUNNEL: "h_tunnel", V_TUNNEL: "v_tunnel",
                  CROSS: "cross", BAY: "bay", HIGHWAY_H: "highway_h", HIGHWAY_V: "highway_v", POCKET: "pocket"}
    histogram = collections.Counter(zone_names[z] for z in layout.zone if z != WALL)
    connected, forward, backward, total = strongly_connected(layout, weights)

    os.makedirs(args.out_dir, exist_ok=True)
    map_name = os.path.basename(args.map)
    gg_path = os.path.join(args.out_dir, "warehouse_flowlane_gg.txt")
    flow_path = os.path.join(args.out_dir, "warehouse.flow")
    write_gg_txt(gg_path, map_name, layout, weights)
    write_flow(flow_path, layout.rows, layout.cols, flow_arrows)

    print(f"map {layout.rows}x{layout.cols}")
    print("zones:", dict(histogram))
    print(f"strongly_connected={connected} forward_reach={forward} backward_reach={backward} free={total}")
    print(f"wrote {gg_path}")
    print(f"wrote {flow_path}")


if __name__ == "__main__":
    main()
