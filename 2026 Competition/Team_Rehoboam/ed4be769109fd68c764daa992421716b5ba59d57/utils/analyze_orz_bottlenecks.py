#!/usr/bin/env python3

from __future__ import annotations

import argparse
import json
import math
import struct
import zlib
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable


@dataclass
class CorridorHotspot:
    rank_score: int
    corridor_id: int
    cells: list[int]
    endpoints: list[int]
    bbox: tuple[int, int, int, int]
    center: tuple[int, int]
    base_score: int
    openness_a: int
    openness_b: int


def parse_map(path: Path) -> tuple[int, int, list[str], list[bool]]:
    with path.open("r", encoding="utf-8") as fh:
        lines = [line.rstrip("\n") for line in fh]
    if len(lines) < 4 or lines[0] != "type octile":
        raise ValueError(f"unexpected map header in {path}")
    rows = int(lines[1].split()[1])
    cols = int(lines[2].split()[1])
    grid = lines[4 : 4 + rows]
    if len(grid) != rows:
        raise ValueError("map row count mismatch")
    free = []
    for row in grid:
        if len(row) != cols:
            raise ValueError("map column count mismatch")
        for ch in row:
            free.append(ch == ".")
    return rows, cols, grid, free


def build_prefix(rows: int, cols: int, free: list[bool]) -> list[int]:
    prefix = [0] * ((rows + 1) * (cols + 1))
    stride = cols + 1
    for r in range(rows):
        row_sum = 0
        for c in range(cols):
            row_sum += 1 if free[r * cols + c] else 0
            prefix[(r + 1) * stride + (c + 1)] = prefix[r * stride + (c + 1)] + row_sum
    return prefix


def rect_sum(prefix: list[int], rows: int, cols: int, r0: int, c0: int, r1: int, c1: int) -> int:
    stride = cols + 1
    r0 = max(0, r0)
    c0 = max(0, c0)
    r1 = min(rows - 1, r1)
    c1 = min(cols - 1, c1)
    if r0 > r1 or c0 > c1:
        return 0
    rr0 = r0
    cc0 = c0
    rr1 = r1 + 1
    cc1 = c1 + 1
    return (
        prefix[rr1 * stride + cc1]
        - prefix[rr0 * stride + cc1]
        - prefix[rr1 * stride + cc0]
        + prefix[rr0 * stride + cc0]
    )


def neighbors(index: int, rows: int, cols: int, free: list[bool]) -> list[int]:
    r = index // cols
    c = index % cols
    out: list[int] = []
    if c + 1 < cols:
        nxt = index + 1
        if free[nxt]:
            out.append(nxt)
    if r + 1 < rows:
        nxt = index + cols
        if free[nxt]:
            out.append(nxt)
    if c > 0:
        nxt = index - 1
        if free[nxt]:
            out.append(nxt)
    if r > 0:
        nxt = index - cols
        if free[nxt]:
            out.append(nxt)
    return out


def compute_degrees(rows: int, cols: int, free: list[bool]) -> list[int]:
    degrees = [0] * (rows * cols)
    for idx, ok in enumerate(free):
        if ok:
            degrees[idx] = len(neighbors(idx, rows, cols, free))
    return degrees


def local_openness(prefix: list[int], rows: int, cols: int, location: int, radius: int) -> int:
    r = location // cols
    c = location % cols
    return rect_sum(prefix, rows, cols, r - radius, c - radius, r + radius, c + radius)


def corridor_hotspots(rows: int, cols: int, free: list[bool]) -> list[CorridorHotspot]:
    degrees = compute_degrees(rows, cols, free)
    is_core = [d == 2 for d in degrees]
    visited = bytearray(rows * cols)
    prefix = build_prefix(rows, cols, free)
    hotspots: list[CorridorHotspot] = []
    corridor_id = 0

    for start in range(rows * cols):
        if not is_core[start] or visited[start]:
            continue

        queue: deque[int] = deque([start])
        visited[start] = 1
        component: list[int] = []
        endpoints: set[int] = set()

        while queue:
            current = queue.popleft()
            component.append(current)
            for nxt in neighbors(current, rows, cols, free):
                if is_core[nxt]:
                    if not visited[nxt]:
                        visited[nxt] = 1
                        queue.append(nxt)
                else:
                    endpoints.add(nxt)

        if len(component) < 2 and len(endpoints) < 2:
            continue

        endpoint_pressure = 12 if len(endpoints) <= 2 else 6 if len(endpoints) == 3 else 2
        base_score = min(48, len(component) * 2 + endpoint_pressure)

        rows_only = [cell // cols for cell in component]
        cols_only = [cell % cols for cell in component]
        r0 = min(rows_only)
        r1 = max(rows_only)
        c0 = min(cols_only)
        c1 = max(cols_only)
        bbox = (r0, c0, r1, c1)
        center = ((r0 + r1) // 2, (c0 + c1) // 2)

        endpoint_list = sorted(endpoints)
        openness = [local_openness(prefix, rows, cols, ep, 18) for ep in endpoint_list[:2]]
        openness_a = openness[0] if len(openness) > 0 else 0
        openness_b = openness[1] if len(openness) > 1 else 0
        junction_bonus = min(400, openness_a + openness_b)
        endpoint_bonus = 120 if len(endpoint_list) == 2 else 40 if len(endpoint_list) == 3 else 0
        rank_score = base_score * 100 + junction_bonus + endpoint_bonus

        hotspots.append(
            CorridorHotspot(
                rank_score=rank_score,
                corridor_id=corridor_id,
                cells=component,
                endpoints=endpoint_list,
                bbox=bbox,
                center=center,
                base_score=base_score,
                openness_a=openness_a,
                openness_b=openness_b,
            )
        )
        corridor_id += 1

    hotspots.sort(key=lambda item: item.rank_score, reverse=True)
    return hotspots


def select_distinct_hotspots(hotspots: list[CorridorHotspot], limit: int = 12) -> list[CorridorHotspot]:
    selected: list[CorridorHotspot] = []
    for hotspot in hotspots:
        hr, hc = hotspot.center
        too_close = False
        for other in selected:
            orow, ocol = other.center
            if abs(hr - orow) <= 30 and abs(hc - ocol) <= 30:
                too_close = True
                break
        if too_close:
            continue
        selected.append(hotspot)
        if len(selected) >= limit:
            break
    return selected


def make_rgb(width: int, height: int, color: tuple[int, int, int]) -> bytearray:
    return bytearray(color * (width * height))


def set_px(buf: bytearray, width: int, x: int, y: int, color: tuple[int, int, int]) -> None:
    if x < 0 or y < 0 or x >= width:
        return
    idx = (y * width + x) * 3
    if idx < 0 or idx + 2 >= len(buf):
        return
    buf[idx : idx + 3] = bytes(color)


def draw_rect_outline(
    buf: bytearray,
    width: int,
    height: int,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    color: tuple[int, int, int],
    thickness: int = 2,
) -> None:
    x0 = max(0, x0)
    y0 = max(0, y0)
    x1 = min(width - 1, x1)
    y1 = min(height - 1, y1)
    for t in range(thickness):
        for x in range(x0, x1 + 1):
            set_px(buf, width, x, y0 + t, color)
            set_px(buf, width, x, y1 - t, color)
        for y in range(y0, y1 + 1):
            set_px(buf, width, x0 + t, y, color)
            set_px(buf, width, x1 - t, y, color)


def draw_fill(
    buf: bytearray, width: int, x0: int, y0: int, x1: int, y1: int, color: tuple[int, int, int]
) -> None:
    for y in range(y0, y1 + 1):
        for x in range(x0, x1 + 1):
            set_px(buf, width, x, y, color)


FONT = {
    "0": ["111", "101", "101", "101", "111"],
    "1": ["010", "110", "010", "010", "111"],
    "2": ["111", "001", "111", "100", "111"],
    "3": ["111", "001", "111", "001", "111"],
    "4": ["101", "101", "111", "001", "001"],
    "5": ["111", "100", "111", "001", "111"],
    "6": ["111", "100", "111", "101", "111"],
    "7": ["111", "001", "001", "001", "001"],
    "8": ["111", "101", "111", "101", "111"],
    "9": ["111", "101", "111", "001", "111"],
}


def draw_text(buf: bytearray, width: int, x: int, y: int, text: str, color: tuple[int, int, int], scale: int) -> None:
    cursor = x
    for ch in text:
        glyph = FONT.get(ch)
        if glyph is None:
            cursor += 4 * scale
            continue
        for gy, row in enumerate(glyph):
            for gx, bit in enumerate(row):
                if bit != "1":
                    continue
                draw_fill(
                    buf,
                    width,
                    cursor + gx * scale,
                    y + gy * scale,
                    cursor + (gx + 1) * scale - 1,
                    y + (gy + 1) * scale - 1,
                    color,
                )
        cursor += 4 * scale


def write_png(path: Path, width: int, height: int, rgb: bytearray) -> None:
    def chunk(tag: bytes, data: bytes) -> bytes:
        return (
            struct.pack("!I", len(data))
            + tag
            + data
            + struct.pack("!I", zlib.crc32(tag + data) & 0xFFFFFFFF)
        )

    raw = bytearray()
    row_bytes = width * 3
    for y in range(height):
        raw.append(0)
        start = y * row_bytes
        raw.extend(rgb[start : start + row_bytes])

    png = bytearray(b"\x89PNG\r\n\x1a\n")
    ihdr = struct.pack("!IIBBBBB", width, height, 8, 2, 0, 0, 0)
    png.extend(chunk(b"IHDR", ihdr))
    png.extend(chunk(b"IDAT", zlib.compress(bytes(raw), level=9)))
    png.extend(chunk(b"IEND", b""))
    path.write_bytes(png)


def render_overview(
    rows: int,
    cols: int,
    free: list[bool],
    hotspots: list[CorridorHotspot],
    out_path: Path,
) -> None:
    rgb = make_rgb(cols, rows, (28, 28, 30))
    for idx, ok in enumerate(free):
        if not ok:
            continue
        r = idx // cols
        c = idx % cols
        set_px(rgb, cols, c, r, (236, 236, 236))

    colors = [
        (255, 64, 64),
        (255, 128, 0),
        (255, 196, 0),
        (80, 180, 255),
        (0, 220, 180),
        (180, 120, 255),
    ]
    for rank, hotspot in enumerate(hotspots, start=1):
        r0, c0, r1, c1 = hotspot.bbox
        margin = 10
        color = colors[(rank - 1) % len(colors)]
        draw_rect_outline(rgb, cols, rows, c0 - margin, r0 - margin, c1 + margin, r1 + margin, color, 2)
        tag_x = max(0, c0 - margin)
        tag_y = max(0, r0 - margin - 14)
        draw_fill(rgb, cols, tag_x, tag_y, tag_x + 22, tag_y + 12, color)
        draw_text(rgb, cols, tag_x + 4, tag_y + 2, str(rank), (0, 0, 0), 2)

    write_png(out_path.with_suffix(".png"), cols, rows, rgb)


def render_panels(
    rows: int,
    cols: int,
    free: list[bool],
    hotspots: list[CorridorHotspot],
    out_path: Path,
) -> None:
    panel_w = 300
    panel_h = 220
    cols_panels = 3
    rows_panels = math.ceil(len(hotspots) / cols_panels)
    gap = 12
    canvas_w = cols_panels * panel_w + (cols_panels + 1) * gap
    canvas_h = rows_panels * panel_h + (rows_panels + 1) * gap
    rgb = make_rgb(canvas_w, canvas_h, (245, 245, 245))

    for i, hotspot in enumerate(hotspots):
        pr = i // cols_panels
        pc = i % cols_panels
        ox = gap + pc * (panel_w + gap)
        oy = gap + pr * (panel_h + gap)
        draw_fill(rgb, canvas_w, ox, oy, ox + panel_w - 1, oy + panel_h - 1, (255, 255, 255))
        draw_rect_outline(rgb, canvas_w, canvas_h, ox, oy, ox + panel_w - 1, oy + panel_h - 1, (160, 160, 160), 1)

        r0, c0, r1, c1 = hotspot.bbox
        crop_margin = 24
        sr0 = max(0, r0 - crop_margin)
        sc0 = max(0, c0 - crop_margin)
        sr1 = min(rows - 1, r1 + crop_margin)
        sc1 = min(cols - 1, c1 + crop_margin)
        crop_h = sr1 - sr0 + 1
        crop_w = sc1 - sc0 + 1
        scale = max(1, min((panel_w - 24) // max(1, crop_w), (panel_h - 42) // max(1, crop_h)))
        scale = min(scale, 4)
        img_w = crop_w * scale
        img_h = crop_h * scale
        img_x = ox + (panel_w - img_w) // 2
        img_y = oy + 26 + (panel_h - 26 - img_h) // 2

        cell_set = set(hotspot.cells)
        endpoint_set = set(hotspot.endpoints)
        for rr in range(sr0, sr1 + 1):
            for cc in range(sc0, sc1 + 1):
                idx = rr * cols + cc
                if free[idx]:
                    color = (236, 236, 236)
                    if idx in cell_set:
                        color = (255, 120, 120)
                    elif idx in endpoint_set:
                        color = (70, 170, 255)
                else:
                    color = (28, 28, 30)
                x0 = img_x + (cc - sc0) * scale
                y0 = img_y + (rr - sr0) * scale
                draw_fill(rgb, canvas_w, x0, y0, x0 + scale - 1, y0 + scale - 1, color)

        draw_text(rgb, canvas_w, ox + 8, oy + 8, str(i + 1), (20, 20, 20), 3)

    write_png(out_path.with_suffix(".png"), canvas_w, canvas_h, rgb)


def write_report(path: Path, rows: int, cols: int, hotspots: list[CorridorHotspot]) -> None:
    lines = [
        "# ORZ Bottleneck Report",
        "",
        f"- map size: `{rows} x {cols}`",
        f"- highlighted hotspots: `{len(hotspots)}`",
        "",
        "| rank | corridor_id | rank_score | base_score | center(row,col) | bbox(r0,c0,r1,c1) | endpoints |",
        "| --- | ---: | ---: | ---: | --- | --- | --- |",
    ]
    for rank, hotspot in enumerate(hotspots, start=1):
        endpoint_text = ", ".join(
            f"({ep // cols},{ep % cols})" for ep in hotspot.endpoints[:4]
        )
        lines.append(
            f"| {rank} | {hotspot.corridor_id} | {hotspot.rank_score} | {hotspot.base_score} | "
            f"({hotspot.center[0]},{hotspot.center[1]}) | "
            f"({hotspot.bbox[0]},{hotspot.bbox[1]},{hotspot.bbox[2]},{hotspot.bbox[3]}) | {endpoint_text} |"
        )
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_json(path: Path, rows: int, cols: int, hotspots: list[CorridorHotspot]) -> None:
    payload = {
        "rows": rows,
        "cols": cols,
        "hotspots": [
            {
                "rank": rank,
                "corridor_id": hotspot.corridor_id,
                "rank_score": hotspot.rank_score,
                "base_score": hotspot.base_score,
                "center": {"row": hotspot.center[0], "col": hotspot.center[1]},
                "bbox": {
                    "r0": hotspot.bbox[0],
                    "c0": hotspot.bbox[1],
                    "r1": hotspot.bbox[2],
                    "c1": hotspot.bbox[3],
                },
                "endpoints": [
                    {"row": ep // cols, "col": ep % cols} for ep in hotspot.endpoints
                ],
                "openness_a": hotspot.openness_a,
                "openness_b": hotspot.openness_b,
            }
            for rank, hotspot in enumerate(hotspots, start=1)
        ],
    }
    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", required=True, type=Path)
    parser.add_argument("--out-dir", required=True, type=Path)
    args = parser.parse_args()

    rows, cols, _, free = parse_map(args.map)
    hotspots = select_distinct_hotspots(corridor_hotspots(rows, cols, free), limit=12)

    args.out_dir.mkdir(parents=True, exist_ok=True)
    render_overview(rows, cols, free, hotspots, args.out_dir / "orz_bottleneck_overview.bmp")
    render_panels(rows, cols, free, hotspots, args.out_dir / "orz_bottleneck_panels.bmp")
    write_report(args.out_dir / "orz_bottleneck_report.md", rows, cols, hotspots)
    write_json(args.out_dir / "orz_bottleneck_report.json", rows, cols, hotspots)


if __name__ == "__main__":
    main()
