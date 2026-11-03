#!/usr/bin/env python3
"""
Визуализация GraphGuidance — end-to-end утилита.

Делает всё сама:
  1. Конфигурит/собирает проект (cmake -B build, make -j) — как benchmark.py.
  2. Запускает lifelong с `LORR_DUMP_GG=...` для указанных карт.
  3. Парсит дамп и для каждой пары (направление, действие) рисует:
       - SVG с числом-весом в каждой свободной клетке (vector, бесконечный
         zoom). На картах >100k клеток автоматически переходит на
         pixel-perfect PNG (1 пиксель = 1 клетка), который масштабируется в
         любом просмотрщике через nearest-neighbor без потери качества.
       - Heatmap PNG с цветовой шкалой (matplotlib) — быстрый общий обзор.
       - Сводный 4×4 grid PNG со всеми 16 парами на одной картинке.

Семантика индексов (см. solution/src/environment/action_model.hpp):
  dir   0=EAST(>),    1=SOUTH(v),       2=WEST(<),         3=NORTH(^)
  action 0=FORWARD(F), 1=ROTATE(R) [CW], 2=COUNTER_ROTATE(C), 3=WAIT(w)

Палитра: зелёный = малый вес (выгодно агенту), красный = большой вес (penalty),
чёрный = стена.

Примеры использования:

  # одна карта
  python3 scripts/visualize_gg.py maze-A
  python3 scripts/visualize_gg.py iron --out-dir /tmp/iron_viz

  # список карт
  python3 scripts/visualize_gg.py maze-A maze-B room-A room-B

  # все 11 серверных карт сразу
  python3 scripts/visualize_gg.py --all

  # без сборки (бинарник уже собран)
  python3 scripts/visualize_gg.py maze-A --no-build

  # форсить пересборку
  python3 scripts/visualize_gg.py maze-A --rebuild

  # уже есть готовый дамп — пропустить шаги 1-2
  python3 scripts/visualize_gg.py --from-dump /tmp/maze_a_gg.txt

  # произвольная input.json
  python3 scripts/visualize_gg.py --json example_problems/maze.domain/maze-example_50.json

После запуска вывод лежит в `gg_viz/<map>/` (или то что задано --out-dir).
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

# ---------------------------------------------------------------------------
# Карты и пути.
# ---------------------------------------------------------------------------

# Все 11 серверных карт. Те же пути что в scripts/benchmark.py::TEST_SYSTEM_PARAMS.
SERVER_MAPS: dict[str, str] = {
    "bos":       "example_problems/city.domain/bos.json",
    "fulfill-A": "example_problems/warehouse.domain/fulfill-A.json",
    "fulfill-B": "example_problems/warehouse.domain/fulfill-B.json",
    "fulfill-C": "example_problems/warehouse.domain/fulfill-C.json",
    "iron":      "example_problems/iron_harvest.domain/iron.json",
    "maze-A":    "example_problems/maze.domain/maze-A.json",
    "maze-B":    "example_problems/maze.domain/maze-B.json",
    "orz":       "example_problems/game.domain/orz.json",
    "rand-A":    "example_problems/random64.domain/rand-A.json",
    "room-A":    "example_problems/room.domain/room-A.json",
    "room-B":    "example_problems/room.domain/room-B.json",
}

DIR_LABELS = ["EAST_>", "SOUTH_v", "WEST_<", "NORTH_^"]
DIR_GLYPHS = [">", "v", "<", "^"]
ACTION_LABELS = ["FORWARD_F", "ROTATE_R", "COUNTER_ROTATE_C", "WAIT_w"]
ACTION_GLYPHS = ["F", "R", "C", "w"]
NUM_DIRS = 4
NUM_ACTIONS = 4

# Sentinel-вес из дампа GraphGuidance: «действие полностью заблокировано».
# В C++ BLOCKED_WEIGHT = UINT32_MAX, в .txt сериализуется как символ "x".
# Внутри Python для редактора используем 65535 (UINT16_MAX), чтобы значение
# влезло в Uint16Array и осталось уникально различимым (на наших картах
# реальные веса < 25K). При записи в .txt из save() в editor возвращаем "x".
BLOCKED_WEIGHT_INTERNAL = 65535


def repo_root() -> Path:
    return Path(__file__).resolve().parent.parent


# ---------------------------------------------------------------------------
# Сборка (как benchmark.py).
# ---------------------------------------------------------------------------


def darwin_cmake_extra(repo: Path) -> list[str]:
    if sys.platform != "darwin":
        return []
    brew = shutil.which("brew")
    if not brew:
        return []
    try:
        boost = subprocess.run(
            [brew, "--prefix", "boost"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    except (subprocess.CalledProcessError, FileNotFoundError):
        return []
    return ["-DBoost_NO_BOOST_CMAKE=ON", f"-DBoost_ROOT={boost}"]


def configure_and_build(repo: Path, build_dir: Path, jobs: int, rebuild: bool) -> None:
    if rebuild and build_dir.exists():
        print(f"[gg-viz] --rebuild: removing {build_dir}")
        shutil.rmtree(build_dir)
    cmake_cache = build_dir / "CMakeCache.txt"
    if not cmake_cache.exists():
        cmd = [
            "cmake",
            "-B", str(build_dir),
            "-S", str(repo),
            "-DCMAKE_BUILD_TYPE=Release",
            "-DBUILD_TESTS=OFF",
            "-DENABLE_ASSERT=ON",
            *darwin_cmake_extra(repo),
        ]
        print(f"[gg-viz] $ {' '.join(cmd)}")
        subprocess.run(cmd, check=True, cwd=str(repo))
    build_cmd = ["cmake", "--build", str(build_dir), "--target", "lifelong", f"-j{jobs}"]
    print(f"[gg-viz] $ {' '.join(build_cmd)}")
    subprocess.run(build_cmd, check=True, cwd=str(repo))


# ---------------------------------------------------------------------------
# Запуск lifelong для дампа GG.
# ---------------------------------------------------------------------------


def run_dump(
    repo: Path, lifelong_bin: Path, input_json: Path, dump_path: Path
) -> None:
    if not lifelong_bin.exists():
        raise RuntimeError(f"lifelong binary not found: {lifelong_bin}")
    if not input_json.exists():
        raise RuntimeError(f"input json not found: {input_json}")
    env = dict(os.environ)
    env["LORR_DUMP_GG"] = str(dump_path)
    env["LORR_DUMP_GG_FORCE_ENABLE"] = "1"
    cmd = [
        str(lifelong_bin),
        "--inputFile", str(input_json),
        "--simulationTime", "1",
        "-o", str(repo / "build" / "_gg_dump_out.json"),
    ]
    print(f"[gg-viz] $ LORR_DUMP_GG={dump_path} ./build/lifelong --inputFile {input_json}")
    proc = subprocess.run(
        cmd, cwd=str(repo), env=env, capture_output=True, text=True
    )
    # Hook делает exit(0) сразу после дампа, но процесс может вернуть и другое
    # значение если lifelong сам отрабатывает дольше. Главное — что файл
    # создан.
    if not dump_path.exists():
        sys.stderr.write("[gg-viz] DUMP FAILED — lifelong stderr:\n")
        sys.stderr.write(proc.stderr)
        sys.stderr.write("\n[gg-viz] lifelong stdout:\n")
        sys.stderr.write(proc.stdout)
        raise RuntimeError(f"dump file not created: {dump_path}")


# ---------------------------------------------------------------------------
# Парсинг дампа.
# ---------------------------------------------------------------------------


@dataclass
class GGDump:
    map_type: str
    map_name: str
    guidance_enabled: bool
    rows: int
    cols: int
    grid: list[str]
    weights: list[list[list[int]]]


def parse_dump(path: Path) -> GGDump:
    with path.open() as f:
        text = f.read()
    lines = text.splitlines()
    idx = 0

    def take(prefix: str) -> str:
        nonlocal idx
        line = lines[idx]
        if not line.startswith(prefix):
            raise ValueError(f"Expected '{prefix}...', got: {line!r}")
        idx += 1
        return line[len(prefix):].strip()

    map_type = take("MAP_TYPE ")
    map_name = take("MAP_NAME ")
    guidance_enabled = take("GUIDANCE_ENABLED ") == "1"
    rows = int(take("ROWS "))
    cols = int(take("COLS "))

    if lines[idx] != "MAP_GRID":
        raise ValueError(f"Expected 'MAP_GRID', got: {lines[idx]!r}")
    idx += 1
    grid: list[str] = []
    for _ in range(rows):
        row = lines[idx]
        if len(row) != cols:
            raise ValueError(f"Map row width {len(row)} != cols {cols}: {row!r}")
        grid.append(row)
        idx += 1

    if lines[idx] != "GG":
        raise ValueError(f"Expected 'GG', got: {lines[idx]!r}")
    idx += 1

    gg_header = lines[idx].split()
    if len(gg_header) != 2:
        raise ValueError(f"Expected 'GG <rows> <cols>', got: {lines[idx]!r}")
    gg_rows, gg_cols = int(gg_header[0]), int(gg_header[1])
    if gg_rows != rows or gg_cols != cols:
        raise ValueError(
            f"GG header dims ({gg_rows}x{gg_cols}) don't match map ({rows}x{cols})"
        )
    idx += 1

    expected_per_line = rows * cols
    weights: list[list[list[int]]] = [
        [[0] * expected_per_line for _ in range(NUM_ACTIONS)]
        for _ in range(NUM_DIRS)
    ]
    for d in range(NUM_DIRS):
        for a in range(NUM_ACTIONS):
            row_line = lines[idx]
            idx += 1
            tokens = row_line.split()
            if len(tokens) != expected_per_line:
                raise ValueError(
                    f"GG row dir={d} action={a}: expected {expected_per_line} tokens, "
                    f"got {len(tokens)}"
                )
            # "x"/"X" — sentinel заблокированной клетки из C++ operator<<.
            # Маппим в BLOCKED_WEIGHT_INTERNAL (65535), чтобы значение влезло
            # в Uint16Array editor'а; на сохранении JS вернёт "x" в .txt.
            weights[d][a] = [
                BLOCKED_WEIGHT_INTERNAL if t in ("x", "X") else int(t)
                for t in tokens
            ]

    return GGDump(
        map_type=map_type,
        map_name=map_name,
        guidance_enabled=guidance_enabled,
        rows=rows,
        cols=cols,
        grid=grid,
        weights=weights,
    )


# ---------------------------------------------------------------------------
# Рендеринг.
# ---------------------------------------------------------------------------


def color_for_weight(w: int, w_min: int, w_max: int) -> str:
    if w_max <= w_min:
        return "#dddddd"
    t = (w - w_min) / (w_max - w_min)
    t = max(0.0, min(1.0, t))
    if t < 0.5:
        u = t * 2.0
        r = int(round(46 + (255 - 46) * u))
        g = int(round(160 + (220 - 160) * u))
        b = int(round(60 + (60 - 60) * u))
    else:
        u = (t - 0.5) * 2.0
        r = int(round(255 + (200 - 255) * u))
        g = int(round(220 + (40 - 220) * u))
        b = int(round(60 + (40 - 60) * u))
    return f"#{r:02x}{g:02x}{b:02x}"


def escape_xml(s: str) -> str:
    return (
        s.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def _svg_geometry(rows: int, cols: int, cell_size: int) -> tuple[int, int, int, int]:
    margin = max(8, cell_size)
    title_h = max(28, cell_size + 10)
    width = cols * cell_size + 2 * margin
    height = rows * cell_size + 2 * margin + title_h
    return margin, title_h, width, height


def _svg_title(dump: GGDump, dir_idx: int, action_idx: int, w_min: int, w_max: int, suffix: str = "") -> str:
    return (
        f"{dump.map_name} | dir={DIR_GLYPHS[dir_idx]} ({DIR_LABELS[dir_idx]}) | "
        f"action={ACTION_GLYPHS[action_idx]} ({ACTION_LABELS[action_idx]}) | "
        f"weight range [{w_min}, {w_max}]{suffix}"
    )


def _free_weight_range(dump: GGDump, dir_idx: int, action_idx: int) -> tuple[int, int]:
    plane = dump.weights[dir_idx][action_idx]
    free_weights = [
        plane[x * dump.cols + y]
        for x in range(dump.rows)
        for y in range(dump.cols)
        if dump.grid[x][y] == "."
    ]
    if not free_weights:
        return 0, 1
    return min(free_weights), max(free_weights)


def render_svg(
    dump: GGDump,
    dir_idx: int,
    action_idx: int,
    out_path: Path,
    cell_size: int,
    show_numbers: bool,
) -> None:
    """Native vector SVG: каждая клетка — отдельный <rect>, числа (опционально) —
    отдельный <text>. Подходит для карт ≤ ~100k клеток. На огромных картах
    генерация порождает миллионы элементов и итоговый файл не открывается."""
    margin, title_h, width, height = _svg_geometry(dump.rows, dump.cols, cell_size)
    plane = dump.weights[dir_idx][action_idx]
    w_min, w_max = _free_weight_range(dump, dir_idx, action_idx)
    suffix = " | with numbers" if show_numbers else " | no numbers"
    title = _svg_title(dump, dir_idx, action_idx, w_min, w_max, suffix)

    parts: list[str] = []
    parts.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" '
        f'width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}" '
        f'shape-rendering="crispEdges" font-family="monospace">'
    )
    parts.append(f'<rect width="{width}" height="{height}" fill="white"/>')
    parts.append(
        f'<text x="{margin}" y="{title_h - 8}" '
        f'font-size="{max(12, cell_size // 2)}" fill="black">{escape_xml(title)}</text>'
    )

    font_size = max(6, int(cell_size * 0.45))
    for x in range(dump.rows):
        for y in range(dump.cols):
            cx = margin + y * cell_size
            cy = margin + title_h + x * cell_size
            if dump.grid[x][y] == "@":
                parts.append(
                    f'<rect x="{cx}" y="{cy}" width="{cell_size}" height="{cell_size}" '
                    f'fill="#222222"/>'
                )
                continue
            w = plane[x * dump.cols + y]
            fill = color_for_weight(w, w_min, w_max)
            parts.append(
                f'<rect x="{cx}" y="{cy}" width="{cell_size}" height="{cell_size}" '
                f'fill="{fill}" stroke="#999999" stroke-width="0.3"/>'
            )
            if show_numbers and cell_size >= 8:
                tx = cx + cell_size / 2
                ty = cy + cell_size / 2 + font_size / 3
                parts.append(
                    f'<text x="{tx:.1f}" y="{ty:.1f}" font-size="{font_size}" '
                    f'fill="black" text-anchor="middle">{w}</text>'
                )
    parts.append("</svg>")
    out_path.write_text("\n".join(parts), encoding="utf-8")


def _build_rgb_for_plane(dump: GGDump, dir_idx: int, action_idx: int):
    """Возвращает (rgb-array uint8 [rows, cols, 3], w_min, w_max)."""
    import numpy as np

    rows, cols = dump.rows, dump.cols
    plane = np.array(dump.weights[dir_idx][action_idx], dtype=float).reshape(rows, cols)
    wall_mask = np.array(
        [[dump.grid[x][y] == "@" for y in range(cols)] for x in range(rows)],
        dtype=bool,
    )

    free_vals = plane[~wall_mask]
    if free_vals.size == 0:
        w_min, w_max = 0.0, 1.0
    else:
        w_min, w_max = float(free_vals.min()), float(free_vals.max())
    if w_max <= w_min:
        norm = np.zeros_like(plane)
    else:
        norm = np.clip((plane - w_min) / (w_max - w_min), 0.0, 1.0)

    rgb = np.zeros((rows, cols, 3), dtype=np.uint8)
    low_r, low_g, low_b = 46, 160, 60
    mid_r, mid_g, mid_b = 255, 220, 60
    high_r, high_g, high_b = 200, 40, 40
    lower = norm < 0.5
    u = np.where(lower, norm * 2.0, (norm - 0.5) * 2.0)
    r1 = (low_r + (mid_r - low_r) * u).astype(np.uint8)
    g1 = (low_g + (mid_g - low_g) * u).astype(np.uint8)
    b1 = (low_b + (mid_b - low_b) * u).astype(np.uint8)
    r2 = (mid_r + (high_r - mid_r) * u).astype(np.uint8)
    g2 = (mid_g + (high_g - mid_g) * u).astype(np.uint8)
    b2 = (mid_b + (high_b - mid_b) * u).astype(np.uint8)
    rgb[..., 0] = np.where(lower, r1, r2)
    rgb[..., 1] = np.where(lower, g1, g2)
    rgb[..., 2] = np.where(lower, b1, b2)
    rgb[wall_mask] = (34, 34, 34)
    return rgb, w_min, w_max


def render_pixel_perfect_png(
    dump: GGDump,
    dir_idx: int,
    action_idx: int,
    out_path: Path,
    upscale: int = 1,
) -> None:
    try:
        import numpy as np  # noqa: F401
    except ImportError as e:
        sys.stderr.write(f"numpy not available: {e}\n")
        return

    rgb, _w_min, _w_max = _build_rgb_for_plane(dump, dir_idx, action_idx)
    rows, cols = dump.rows, dump.cols

    try:
        from PIL import Image
        img = Image.fromarray(rgb, mode="RGB")
        if upscale > 1:
            img = img.resize((cols * upscale, rows * upscale), Image.NEAREST)
        img.save(out_path, format="PNG", optimize=True)
        return
    except ImportError:
        pass

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig = plt.figure(figsize=(cols / 100.0, rows / 100.0), dpi=100)
        ax = fig.add_axes([0, 0, 1, 1])
        ax.set_axis_off()
        ax.imshow(rgb, interpolation="nearest")
        fig.savefig(out_path, dpi=100, pad_inches=0)
        plt.close(fig)
    except ImportError:
        sys.stderr.write(
            f"Neither PIL nor matplotlib available; skipping pixel-PNG: {out_path}\n"
        )


def _make_embedded_png_data_uri(rgb) -> str:
    import base64
    import io
    from PIL import Image

    img = Image.fromarray(rgb, mode="RGB")
    buf = io.BytesIO()
    img.save(buf, format="PNG", optimize=True)
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode("ascii")


def render_svg_with_embedded_png(
    dump: GGDump,
    dir_idx: int,
    action_idx: int,
    out_path: Path,
    cell_size: int,
) -> None:
    """SVG для огромных карт: embedded base64-PNG с image-rendering:pixelated.
    Открывается в Chrome / Safari / Inkscape / VS Code как векторный файл,
    при zoom каждый пиксель PNG = клетка масштабируется без блюра. Числа НЕ
    рендерим — для интерактивного просмотра с числами есть viewer.html."""
    try:
        import numpy as np  # noqa: F401
        from PIL import Image  # noqa: F401
    except ImportError as e:
        sys.stderr.write(
            f"PIL/numpy required for embedded-PNG SVG; falling back to pixel-PNG: {e}\n"
        )
        png_path = out_path.with_suffix(".png")
        render_pixel_perfect_png(dump, dir_idx, action_idx, png_path)
        return

    rgb, w_min, w_max = _build_rgb_for_plane(dump, dir_idx, action_idx)
    rows, cols = dump.rows, dump.cols

    data_uri = _make_embedded_png_data_uri(rgb)

    margin, title_h, width, height = _svg_geometry(rows, cols, cell_size)
    inner_w = cols * cell_size
    inner_h = rows * cell_size
    title = _svg_title(dump, dir_idx, action_idx, int(w_min), int(w_max), " | embedded PNG")

    parts: list[str] = []
    parts.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" '
        f'width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}" font-family="monospace">'
    )
    parts.append(f'<rect width="{width}" height="{height}" fill="white"/>')
    parts.append(
        f'<text x="{margin}" y="{title_h - 8}" '
        f'font-size="{max(12, cell_size // 2)}" fill="black">{escape_xml(title)}</text>'
    )
    parts.append(
        f'<image x="{margin}" y="{margin + title_h}" width="{inner_w}" height="{inner_h}" '
        f'preserveAspectRatio="none" '
        f'style="image-rendering: pixelated; image-rendering: crisp-edges; -ms-interpolation-mode: nearest-neighbor;" '
        f'xlink:href="{data_uri}"/>'
    )
    parts.append("</svg>")
    out_path.write_text("\n".join(parts), encoding="utf-8")


def render_heatmap(dump: GGDump, dir_idx: int, action_idx: int, out_path: Path) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError as e:
        sys.stderr.write(f"matplotlib/numpy not available, skipping heatmap: {e}\n")
        return

    plane = np.array(dump.weights[dir_idx][action_idx], dtype=float).reshape(
        dump.rows, dump.cols
    )
    wall_mask = np.array(
        [[dump.grid[x][y] == "@" for y in range(dump.cols)] for x in range(dump.rows)]
    )
    plane_masked = np.ma.masked_where(wall_mask, plane)
    rows, cols = dump.rows, dump.cols
    aspect = cols / max(rows, 1)
    fig_w = min(20.0, max(6.0, aspect * 8.0))
    fig_h = min(20.0, max(5.0, fig_w / max(aspect, 0.01)))
    fig, ax = plt.subplots(figsize=(fig_w, fig_h), dpi=200)
    cmap = plt.get_cmap("RdYlGn_r")
    cmap.set_bad(color="black")
    im = ax.imshow(plane_masked, cmap=cmap, interpolation="nearest")
    title = (
        f"{dump.map_name} | dir={DIR_GLYPHS[dir_idx]} ({DIR_LABELS[dir_idx]}) | "
        f"action={ACTION_GLYPHS[action_idx]} ({ACTION_LABELS[action_idx]})"
    )
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("col (y)")
    ax.set_ylabel("row (x)")
    fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04, label="weight")
    fig.tight_layout()
    fig.savefig(out_path, dpi=200, bbox_inches="tight")
    plt.close(fig)


RAW_B64_MAX_CELLS = 200_000  # > этого — переходим на PNG-encoded.


def _make_weight_payload(dump: GGDump, dir_idx: int, action_idx: int) -> tuple[str, str]:
    """Возвращает (encoding, payload). encoding ∈ {"raw","png"}.

    raw: little-endian Uint16Array, base64-encoded. Декодируется синхронно
         через atob+Uint16Array.buffer. Используется для маленьких карт
         (≤ RAW_B64_MAX_CELLS клеток) — нет зависимости от PNG-декодера.
    png: 16-bit weight закодирован как (R, G), base64-encoded PNG. Для огромных
         карт даёт ~10× компактнее. Декодируется через `<img>.onload + canvas`."""
    import base64
    import io

    import numpy as np

    rows, cols = dump.rows, dump.cols
    plane = np.array(dump.weights[dir_idx][action_idx], dtype=np.uint16)
    plane = np.clip(plane, 0, 65535)

    if rows * cols <= RAW_B64_MAX_CELLS:
        plane_le = plane.astype("<u2")
        return "raw", base64.b64encode(plane_le.tobytes()).decode("ascii")
    else:
        from PIL import Image

        rgb = np.zeros((rows, cols, 3), dtype=np.uint8)
        rgb[..., 0] = (plane.reshape(rows, cols) >> 8).astype(np.uint8)
        rgb[..., 1] = (plane.reshape(rows, cols) & 0xFF).astype(np.uint8)
        img = Image.fromarray(rgb, mode="RGB")
        buf = io.BytesIO()
        img.save(buf, format="PNG", optimize=True)
        return "png", base64.b64encode(buf.getvalue()).decode("ascii")


def _make_wall_b64(dump: GGDump) -> str:
    import base64

    import numpy as np

    rows, cols = dump.rows, dump.cols
    walls = np.array(
        [[dump.grid[x][y] == "@" for y in range(cols)] for x in range(rows)],
        dtype=np.uint8,
    ).reshape(-1)
    return base64.b64encode(walls.tobytes()).decode("ascii")


def render_html_viewer(dump: GGDump, out_path: Path) -> None:
    """Интерактивный HTML viewer: один файл с inline base64-PNG для всех 16
    пар. Pan (drag), zoom (mouse wheel, anchor on cursor), переключение пар
    (selectors / стрелки), числа автоматически появляются при достаточном
    zoom (cellSize >= 14 px).

    Размер: ~ 16 × PNG_size. На iron ~3-5 MB. Открывается мгновенно в любом
    браузере, кэшируется."""
    try:
        import numpy as np  # noqa: F401
        from PIL import Image  # noqa: F401
    except ImportError:
        sys.stderr.write("PIL/numpy required for HTML viewer; skipping\n")
        return
    import json

    payloads = [
        [_make_weight_payload(dump, d, a) for a in range(NUM_ACTIONS)]
        for d in range(NUM_DIRS)
    ]
    encoding = payloads[0][0][0]
    weights_data = [[p[1] for p in row] for row in payloads]
    walls_b64 = _make_wall_b64(dump)
    ranges = [
        [list(_free_weight_range(dump, d, a)) for a in range(NUM_ACTIONS)]
        for d in range(NUM_DIRS)
    ]
    title_text = f"{dump.map_name} ({dump.map_type}, {dump.rows}×{dump.cols})"

    html = """<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="utf-8">
<title>__TITLE__ — GG viewer</title>
<style>
  html, body { margin: 0; padding: 0; height: 100%; overflow: hidden;
               font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
               background: #1a1a1a; color: #eee; }
  #toolbar { padding: 8px 12px; background: #2a2a2a; border-bottom: 1px solid #444;
             display: flex; gap: 12px; align-items: center; flex-wrap: wrap;
             font-size: 13px; }
  #toolbar strong { color: #fff; }
  select, button { font-size: 13px; padding: 4px 6px; background: #333; color: #eee;
                   border: 1px solid #555; border-radius: 3px; }
  button { cursor: pointer; }
  button:hover { background: #444; }
  #info { padding: 4px 12px; background: #222; font-size: 11px; color: #aaa;
          border-bottom: 1px solid #333; font-family: monospace; }
  #wrap { position: relative; width: 100%; height: calc(100% - 70px); }
  canvas { display: block; cursor: grab; image-rendering: pixelated; }
  canvas:active { cursor: grabbing; }
  .hint { color: #888; font-size: 11px; }
</style>
</head>
<body>
<div id="toolbar">
  <strong>__TITLE__</strong>
  <span>guidance_enabled = __GUIDANCE_ENABLED__</span>
  <label>dir:
    <select id="dirSel">
      <option value="0">0  EAST  &gt;</option>
      <option value="1">1  SOUTH v</option>
      <option value="2">2  WEST  &lt;</option>
      <option value="3">3  NORTH ^</option>
    </select>
  </label>
  <label>action:
    <select id="actionSel">
      <option value="0">0  FORWARD        F</option>
      <option value="1">1  ROTATE         R (CW)</option>
      <option value="2">2  COUNTER_ROTATE C (CCW)</option>
      <option value="3">3  WAIT           w</option>
    </select>
  </label>
  <button id="resetBtn">Reset view (R)</button>
  <button id="numBtn">Force numbers</button>
  <span class="hint">drag/WASD = pan • wheel/+- = zoom • ←→ dir • ↑↓ action</span>
</div>
<div id="info">loading…</div>
<div id="wrap"><canvas id="cv"></canvas></div>
<script>
const ROWS = __ROWS__;
const COLS = __COLS__;
const WEIGHTS_DATA = __WEIGHTS_B64__;
const WALLS_B64 = __WALLS_B64__;
const ENCODING = __ENCODING__;  // "raw" or "png"
const RANGES = __RANGES__;
const DIR_GLYPHS = ["EAST >","SOUTH v","WEST <","NORTH ^"];
const ACTION_GLYPHS = ["FORWARD F","ROTATE R","COUNTER_ROTATE C","WAIT w"];

function decodeBase64ToUint8(b64) {
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}
function decodeB64Uint16(b64) {
  const u8 = decodeBase64ToUint8(b64);
  return new Uint16Array(u8.buffer, u8.byteOffset, u8.byteLength / 2);
}
function decodePngB64ToUint16(b64) {
  // Returns Promise<Uint16Array> by drawing PNG to offscreen canvas.
  return new Promise((resolve, reject) => {
    const img = new Image();
    img.onload = () => {
      try {
        const tmp = document.createElement('canvas');
        tmp.width = img.width; tmp.height = img.height;
        const tctx = tmp.getContext('2d');
        tctx.drawImage(img, 0, 0);
        const px = tctx.getImageData(0, 0, img.width, img.height).data;
        const N = img.width * img.height;
        const w = new Uint16Array(N);
        for (let i = 0; i < N; i++) w[i] = (px[i*4] << 8) | px[i*4+1];
        resolve(w);
      } catch (e) { reject(e); }
    };
    img.onerror = (e) => reject(new Error('PNG load failed: ' + (e && e.message || e)));
    img.src = 'data:image/png;base64,' + b64;
  });
}
async function loadAllWeights() {
  const out = [[null,null,null,null],[null,null,null,null],[null,null,null,null],[null,null,null,null]];
  if (ENCODING === 'raw') {
    for (let d = 0; d < 4; d++)
      for (let a = 0; a < 4; a++)
        out[d][a] = decodeB64Uint16(WEIGHTS_DATA[d][a]);
  } else {
    for (let d = 0; d < 4; d++) {
      for (let a = 0; a < 4; a++) {
        out[d][a] = await decodePngB64ToUint16(WEIGHTS_DATA[d][a]);
      }
    }
  }
  return out;
}

let weights = [[null,null,null,null],[null,null,null,null],[null,null,null,null],[null,null,null,null]];
let wallMask = null;
const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
const dirSel = document.getElementById('dirSel');
const actionSel = document.getElementById('actionSel');
const info = document.getElementById('info');
const resetBtn = document.getElementById('resetBtn');
const numBtn = document.getElementById('numBtn');

let cellSize = 16;
let viewX = 0, viewY = 0;
let dragging = false, lastX = 0, lastY = 0;
let forceNumbers = false;

function resize() {
  const wrap = cv.parentElement;
  cv.width = wrap.clientWidth;
  cv.height = wrap.clientHeight;
}
window.addEventListener('resize', () => { resize(); draw(); });

function colorFor(w, wmin, wmax) {
  if (wmax <= wmin) return '#dddddd';
  let t = (w - wmin) / (wmax - wmin);
  t = Math.max(0, Math.min(1, t));
  let r, g, b;
  if (t < 0.5) {
    const u = t * 2;
    r = Math.round(46 + (255-46)*u);
    g = Math.round(160 + (220-160)*u);
    b = 60;
  } else {
    const u = (t - 0.5) * 2;
    r = Math.round(255 + (200-255)*u);
    g = Math.round(220 + (40-220)*u);
    b = Math.round(60 + (40-60)*u);
  }
  return `rgb(${r},${g},${b})`;
}

function draw() {
  const d = parseInt(dirSel.value);
  const a = parseInt(actionSel.value);
  const w = weights[d][a];
  const wall = wallMask;
  if (!w) return;
  const wmin = RANGES[d][a][0];
  const wmax = RANGES[d][a][1];

  ctx.fillStyle = '#1a1a1a';
  ctx.fillRect(0, 0, cv.width, cv.height);

  const xMin = Math.max(0, Math.floor(-viewY / cellSize));
  const xMax = Math.min(ROWS, Math.ceil((cv.height - viewY) / cellSize));
  const yMin = Math.max(0, Math.floor(-viewX / cellSize));
  const yMax = Math.min(COLS, Math.ceil((cv.width - viewX) / cellSize));

  const showNumbers = forceNumbers || cellSize >= 14;
  const fontSize = Math.max(7, Math.floor(cellSize * 0.45));
  if (showNumbers) {
    ctx.font = `${fontSize}px monospace`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
  }

  for (let x = xMin; x < xMax; x++) {
    for (let y = yMin; y < yMax; y++) {
      const idx = x * COLS + y;
      const cx = viewX + y * cellSize;
      const cy = viewY + x * cellSize;
      ctx.fillStyle = wall[idx] ? '#222222' : colorFor(w[idx], wmin, wmax);
      ctx.fillRect(cx, cy, cellSize, cellSize);
      if (cellSize >= 4 && !wall[idx]) {
        ctx.strokeStyle = 'rgba(0,0,0,0.15)';
        ctx.lineWidth = 0.5;
        ctx.strokeRect(cx, cy, cellSize, cellSize);
      }
      if (showNumbers && !wall[idx]) {
        ctx.fillStyle = 'black';
        ctx.fillText(String(w[idx]), cx + cellSize/2, cy + cellSize/2);
      }
    }
  }

  info.textContent = `dir=${DIR_GLYPHS[d]}  action=${ACTION_GLYPHS[a]}  |  ` +
    `weight range [${wmin}, ${wmax}]  |  cellSize ${cellSize.toFixed(1)}px  |  ` +
    (showNumbers ? 'numbers ON' : 'zoom in for numbers (cellSize >= 14)');
}

function selectAndDraw() { draw(); }

dirSel.addEventListener('change', selectAndDraw);
actionSel.addEventListener('change', selectAndDraw);
resetBtn.addEventListener('click', () => { resetView(); });
numBtn.addEventListener('click', () => { forceNumbers = !forceNumbers; draw(); });

cv.addEventListener('mousedown', (e) => { dragging = true; lastX = e.clientX; lastY = e.clientY; });
window.addEventListener('mouseup', () => { dragging = false; });
window.addEventListener('mousemove', (e) => {
  if (!dragging) return;
  viewX += e.clientX - lastX;
  viewY += e.clientY - lastY;
  lastX = e.clientX; lastY = e.clientY;
  draw();
});
cv.addEventListener('wheel', (e) => {
  e.preventDefault();
  const factor = Math.exp(-e.deltaY * 0.0015);
  const newSize = Math.max(0.5, Math.min(120, cellSize * factor));
  const rect = cv.getBoundingClientRect();
  const mx = e.clientX - rect.left;
  const my = e.clientY - rect.top;
  const ratio = newSize / cellSize;
  viewX = mx - (mx - viewX) * ratio;
  viewY = my - (my - viewY) * ratio;
  cellSize = newSize;
  draw();
}, { passive: false });

// ── Плавный WASD/ЦФЫВ pan через requestAnimationFrame с акселерацией ──────
// e.code (KeyW/KeyA/KeyS/KeyD) не зависит от раскладки → ЦФЫВ работает.
// Чем дольше зажата клавиша, тем быстрее едет карта (1× → PAN_MAX_BOOST за
// PAN_BOOST_TIME_MS миллисекунд).
const heldKeys = new Map();   // code → timestamp начала зажатия
let panRafId = null, lastPanT = 0;
const PAN_BOOST_TIME_MS = 2000;
const PAN_MAX_BOOST = 15.0;
function panBaseSpeed() {
  return Math.max(400, Math.min(1500, cellSize * 12));
}
function panBoost(now) {
  let oldest = now;
  for (const t of heldKeys.values()) if (t < oldest) oldest = t;
  const heldMs = now - oldest;
  const t = Math.min(1.0, heldMs / PAN_BOOST_TIME_MS);
  return 1.0 + (PAN_MAX_BOOST - 1.0) * t;
}
function panTick(t) {
  if (heldKeys.size === 0) { panRafId = null; return; }
  if (lastPanT === 0) lastPanT = t;
  const dt = (t - lastPanT) / 1000.0;
  lastPanT = t;
  const now = performance.now();
  const step = panBaseSpeed() * panBoost(now) * dt;
  let dx = 0, dy = 0;
  if (heldKeys.has('KeyW')) dy += step;
  if (heldKeys.has('KeyS')) dy -= step;
  if (heldKeys.has('KeyA')) dx += step;
  if (heldKeys.has('KeyD')) dx -= step;
  if (dx !== 0 || dy !== 0) {
    viewX += dx;
    viewY += dy;
    draw();
  }
  panRafId = requestAnimationFrame(panTick);
}
function ensurePanRaf() {
  if (panRafId === null && heldKeys.size > 0) {
    lastPanT = 0;
    panRafId = requestAnimationFrame(panTick);
  }
}

function zoomBy(factor) {
  const newSize = Math.max(0.5, Math.min(120, cellSize * factor));
  // Зум вокруг центра видимой области, чтобы текущая cell не уползала.
  const cx = cv.width / 2, cy = cv.height / 2;
  const ratio = newSize / cellSize;
  viewX = cx - (cx - viewX) * ratio;
  viewY = cy - (cy - viewY) * ratio;
  cellSize = newSize;
  draw();
}

window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  // WASD/ЦФЫВ pan через e.code (раскладко-независимо).
  // Сохраняем timestamp начала зажатия для акселерации (см. panBoost).
  if (e.code === 'KeyW' || e.code === 'KeyA' || e.code === 'KeyS' || e.code === 'KeyD') {
    if (!heldKeys.has(e.code)) heldKeys.set(e.code, performance.now());
    ensurePanRaf();
    e.preventDefault();
    return;
  }
  if (e.key === 'ArrowRight') { dirSel.selectedIndex = (dirSel.selectedIndex + 1) % 4; selectAndDraw(); e.preventDefault(); }
  else if (e.key === 'ArrowLeft') { dirSel.selectedIndex = (dirSel.selectedIndex + 3) % 4; selectAndDraw(); e.preventDefault(); }
  else if (e.key === 'ArrowDown') { actionSel.selectedIndex = (actionSel.selectedIndex + 1) % 4; selectAndDraw(); e.preventDefault(); }
  else if (e.key === 'ArrowUp') { actionSel.selectedIndex = (actionSel.selectedIndex + 3) % 4; selectAndDraw(); e.preventDefault(); }
  else if (e.code === 'KeyR') resetView();
  else if (e.code === 'KeyN') { forceNumbers = !forceNumbers; draw(); }
  // +/- zoom (без необходимости таскать колесо).
  else if (e.key === '+' || e.key === '=') { zoomBy(1.25); e.preventDefault(); }
  else if (e.key === '-' || e.key === '_') { zoomBy(1 / 1.25); e.preventDefault(); }
});
window.addEventListener('keyup', (e) => {
  if (heldKeys.has(e.code)) heldKeys.delete(e.code);
});
window.addEventListener('blur', () => { heldKeys.clear(); });

function resetView() {
  resize();
  cellSize = Math.max(2, Math.min(40,
    Math.floor(Math.min(cv.width, cv.height) / Math.max(ROWS, COLS))));
  viewX = (cv.width  - COLS * cellSize) / 2;
  viewY = (cv.height - ROWS * cellSize) / 2;
  draw();
}

window.addEventListener('error', (e) => {
  info.textContent = 'GLOBAL ERROR: ' + (e.message || e.error);
  console.error(e);
});
(async () => {
  try {
    info.textContent = 'decoding (' + ENCODING + ')…';
    weights = await loadAllWeights();
    wallMask = decodeBase64ToUint8(WALLS_B64);
    resize();
    resetView();
  } catch (err) {
    info.textContent = 'ERROR: ' + (err && err.message || err);
    console.error(err);
  }
})();
</script>
</body>
</html>
"""

    html = (html
        .replace("__TITLE__", title_text)
        .replace("__GUIDANCE_ENABLED__", str(dump.guidance_enabled).lower())
        .replace("__ROWS__", str(dump.rows))
        .replace("__ENCODING__", json.dumps(encoding))
        .replace("__COLS__", str(dump.cols))
        .replace("__WEIGHTS_B64__", json.dumps(weights_data))
        .replace("__WALLS_B64__", json.dumps(walls_b64))
        .replace("__RANGES__", json.dumps(ranges)))
    out_path.write_text(html, encoding="utf-8")


def _read_existing_priority_block(dump: GGDump) -> list[float] | None:
    """PRIORITY-блок (слой agent priority), сохранённый редактором ранее, —
    чтобы перегенерированный editor.html не терял нарисованное поле приоритетов.
    Порядок поиска зеркалит runtime (shared_env_bridge):
    solution/guidance_graphs/<map>_priority.txt, затем <map>.txt.
    Нет файла/блока/размер не совпал → None (JS создаст нейтральное поле)."""
    stem = Path(dump.map_name).stem
    candidates = [
        repo_root() / "solution" / "guidance_graphs" / f"{stem}_priority.txt",
        repo_root() / "solution" / "guidance_graphs" / f"{stem}.txt",
    ]
    path = next((c for c in candidates if c.is_file()), None)
    if path is None:
        return None
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError:
        return None
    try:
        marker = lines.index("PRIORITY")
    except ValueError:
        return None
    header = lines[marker + 1].split() if marker + 1 < len(lines) else []
    if len(header) != 2:
        return None
    try:
        rows, cols = int(header[0]), int(header[1])
    except ValueError:
        return None
    if rows != dump.rows or cols != dump.cols:
        return None
    values: list[float] = []
    for line in lines[marker + 2:]:
        try:
            values.extend(float(tok) for tok in line.split())
        except ValueError:
            return None
        if len(values) >= rows * cols:
            break
    if len(values) < rows * cols:
        return None
    return values[: rows * cols]


def _read_existing_component_block(dump: GGDump) -> list[int] | None:
    """COMPONENT-блок (слой components), сохранённый редактором ранее, — чтобы
    перегенерированный editor.html не терял нарисованную разметку компонент.
    Порядок поиска зеркалит priority-слой:
    solution/guidance_graphs/<map>_component.txt, затем <map>.txt.
    Нет файла/блока/размер не совпал → None (JS создаст пустой слой из -1)."""
    stem = Path(dump.map_name).stem
    candidates = [
        repo_root() / "solution" / "guidance_graphs" / f"{stem}_component.txt",
        repo_root() / "solution" / "guidance_graphs" / f"{stem}.txt",
    ]
    path = next((c for c in candidates if c.is_file()), None)
    if path is None:
        return None
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError:
        return None
    try:
        marker = lines.index("COMPONENT")
    except ValueError:
        return None
    header = lines[marker + 1].split() if marker + 1 < len(lines) else []
    if len(header) != 2:
        return None
    try:
        rows, cols = int(header[0]), int(header[1])
    except ValueError:
        return None
    if rows != dump.rows or cols != dump.cols:
        return None
    values: list[int] = []
    for line in lines[marker + 2:]:
        try:
            values.extend(int(tok) for tok in line.split())
        except ValueError:
            return None
        if len(values) >= rows * cols:
            break
    if len(values) < rows * cols:
        return None
    return values[: rows * cols]


def render_html_editor(dump: GGDump, out_path: Path) -> None:
    """Полноценный редактор GG: click-edit веса, region fill, динамический
    heatmap, save в .txt совместимый с LORR_LOAD_GG=<path> в bridge.

    Содержит ВСЕ 16 пар inline (через PNG-encoded weights), позволяет менять
    значения и сохранять обратно в текстовый формат GraphGuidance::operator<<.

    Дополнительный слой "agent priority" (селектор layer): per-cell множители
    приоритета агентов (float, 1 = нейтрально). Сохраняются PRIORITY-блоком в
    тот же .txt; C++ подхватывает под LORR_PRIORITY_FIELD=FILE|ENABLE
    (см. solution/src/environment/priority_field.hpp).

    Дополнительный слой "components": ручная разметка свободных клеток в
    компоненты (int ≥ 0, -1 = не назначено). Поверх слоя рисуется граф
    компонент (узел = центроид компоненты, ребро = смежность двух компонент,
    подпись ребра = ширина контакта в парах соседних клеток) — заготовка под
    scheduler-расчёт заторов по маршруту агента (какие компоненты/рёбра
    посетит). Сохраняется COMPONENT-блоком в тот же .txt.

    Workflow:
      1. python3 scripts/visualize_gg.py maze-A → создаёт editor.html
      2. Открыть editor.html в Chrome → редактировать → Save → maze-A_edited.txt
      3. LORR_LOAD_GG=maze-A_edited.txt ./build/lifelong --inputFile ... →
         planner использует отредактированный GG.
    """
    try:
        import numpy as np  # noqa: F401
        from PIL import Image  # noqa: F401
    except ImportError:
        sys.stderr.write("PIL/numpy required for HTML editor; skipping\n")
        return
    import json

    payloads = [
        [_make_weight_payload(dump, d, a) for a in range(NUM_ACTIONS)]
        for d in range(NUM_DIRS)
    ]
    encoding = payloads[0][0][0]
    weights_data = [[p[1] for p in row] for row in payloads]
    walls_b64 = _make_wall_b64(dump)
    priority_values = _read_existing_priority_block(dump)
    component_values = _read_existing_component_block(dump)
    title_text = f"{dump.map_name} ({dump.map_type}, {dump.rows}×{dump.cols})"

    html = """<!DOCTYPE html>
<html lang="ru">
<head>
<meta charset="utf-8">
<title>__TITLE__ — GG editor</title>
<style>
  html, body { margin: 0; padding: 0; height: 100%; overflow: hidden;
               font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
               background: #1a1a1a; color: #eee; }
  #toolbar { padding: 8px 12px; background: #2a2a2a; border-bottom: 1px solid #444;
             display: flex; gap: 12px; align-items: center; flex-wrap: wrap;
             font-size: 13px; }
  #toolbar strong { color: #fff; }
  select, button, input { font-size: 13px; padding: 4px 6px; background: #333; color: #eee;
                          border: 1px solid #555; border-radius: 3px; }
  button { cursor: pointer; }
  button:hover { background: #444; }
  button.primary { background: #2563eb; border-color: #1d4ed8; }
  button.primary:hover { background: #1d4ed8; }
  button.danger  { background: #b91c1c; border-color: #991b1b; }
  #info { padding: 4px 12px; background: #222; font-size: 11px; color: #aaa;
          border-bottom: 1px solid #333; font-family: monospace; }
  #wrap { position: relative; width: 100%; height: calc(100% - 110px); }
  canvas { display: block; cursor: crosshair; image-rendering: pixelated; }
  canvas.panning { cursor: grabbing; }
  .hint { color: #888; font-size: 11px; }
  .row { display: flex; gap: 8px; align-items: center; }
  .sep { width: 1px; height: 20px; background: #555; margin: 0 4px; }
  input[type="number"] { width: 80px; }
  #status { color: #4ade80; font-weight: bold; }
</style>
</head>
<body>
<div id="toolbar">
  <strong>__TITLE__</strong>
  <span class="sep"></span>
  <label>dir:
    <select id="dirSel">
      <option value="0">0  EAST  &gt;</option>
      <option value="1">1  SOUTH v</option>
      <option value="2">2  WEST  &lt;</option>
      <option value="3">3  NORTH ^</option>
    </select>
  </label>
  <label>action:
    <select id="actionSel">
      <option value="0">0  FORWARD        F</option>
      <option value="1">1  ROTATE         R (CW)</option>
      <option value="2">2  COUNTER_ROTATE C (CCW)</option>
      <option value="3">3  WAIT           w</option>
    </select>
  </label>
  <label>layer:
    <select id="layerSel" title="gg — веса действий (dir×action); agent priority — per-cell множители приоритета агентов (float, 1 = нейтрально): агент, стоящий в клетке, получает robot_power × значение и строится раньше «паровозика». Сохраняется PRIORITY-блоком в тот же .txt; C++ включается env LORR_PRIORITY_FIELD=FILE|ENABLE (benchmark.py: --priority-fields). components — ручная разметка клеток в компоненты (int ≥ 0, -1 = не назначено): поверх рисуется граф компонент (узел = компонента, ребро = смежность, подпись = ширина контакта); сохраняется COMPONENT-блоком в тот же .txt">
      <option value="gg">GG weights</option>
      <option value="priority">agent priority ×</option>
      <option value="component">components #</option>
    </select>
  </label>
  <label id="compGraphLbl" style="display:none" title="Показывать граф компонент поверх карты: узел = центроид компоненты, ребро = смежность двух компонент, подпись ребра = ширина контакта (число пар соседних клеток)"><input type="checkbox" id="compGraphChk" checked> graph</label>
  <span class="sep"></span>
  <label>tool:
    <select id="toolSel" title="paint/rect — редактируют веса; distance — клик по клетке показывает кратчайшее расстояние из (cell,dir) до каждой клетки с учётом текущих весов и блокировок">
      <option value="paint">paint (click → set weight)</option>
      <option value="rect">rectangle (drag → fill region)</option>
      <option value="pan">pan (drag = move)</option>
      <option value="pick">eyedropper (click → copy weight to brush)</option>
      <option value="distance">distance (click → heatmap of shortest paths)</option>
    </select>
  </label>
  <label>dist:
    <select id="distModeSel" title="forward — кратчайший путь FROM source (куда дойдёт source); backward — кратчайший путь TO source (кто дойдёт до source, как в C++ HeuristicMatrix); both — max(forward, backward), undirectionable клетка показывается unreachable если хотя бы одна сторона недостижима">
      <option value="backward" selected>backward (TO source = HM)</option>
      <option value="forward">forward (FROM source)</option>
      <option value="both">both (max)</option>
    </select>
  </label>
  <label>op:
    <select id="opSel" title="Как brush применяется: = заменить, + прибавить, * умножить (clamp 0..65535), ✕ block — пометить клетку как полностью заблокированную (вес 65535, фиолетовый)">
      <option value="set">= set</option>
      <option value="add">+ add</option>
      <option value="mul">* mul</option>
      <option value="block">✕ block</option>
    </select>
  </label>
  <label>weight: <input id="brush" type="number" value="20" min="0" max="65535" step="1"></label>
  <span class="sep"></span>
  <button id="resetBtn">Reset view (R)</button>
  <button id="numBtn">Force numbers (N)</button>
  <span class="sep"></span>
  <button id="undoBtn" title="Cmd/Ctrl-Z">Undo</button>
  <button id="redoBtn" title="Cmd/Ctrl-Shift-Z">Redo</button>
  <button id="resetPairBtn" class="danger">Reset pair to original</button>
  <button id="resetAllBtn" class="danger">Reset all pairs</button>
  <button id="loadBtn" title="Загрузить актуальный .txt с диска (например solution/guidance_graphs/&lt;map&gt;.txt) — заменит встроенные веса на свежие, включая 'x'-блокировки">Load .txt…</button>
  <button id="saveBtn" class="primary">Save (Cmd/Ctrl-S)</button>
  <button id="saveAsBtn">Save As…</button>
  <span id="status"></span>
</div>
<div id="info">loading…</div>
<div id="wrap"><canvas id="cv"></canvas></div>
<script>
const ROWS = __ROWS__;
const COLS = __COLS__;
const WEIGHTS_DATA = __WEIGHTS_B64__;
const WALLS_B64 = __WALLS_B64__;
const ENCODING = __ENCODING__;
const MAP_TYPE = __MAP_TYPE_JSON__;
const MAP_NAME = __MAP_NAME_JSON__;
const GUIDANCE_ENABLED = __GUIDANCE_ENABLED__;
const MAP_GRID = __MAP_GRID_JSON__;
const DIR_GLYPHS = ["EAST >","SOUTH v","WEST <","NORTH ^"];
const ACTION_GLYPHS = ["FORWARD F","ROTATE R","COUNTER_ROTATE C","WAIT w"];

// Sentinel-вес для «полной блокировки» действия в клетке. UINT16_MAX, чтобы
// влезало в Uint16Array и однозначно отличалось от любых типичных весов карт
// (на наших картах max ~24K). При сохранении просто пишется как 65535 в .txt;
// планировщик увидит запредельную стоимость и не выберет это действие.
const BLOCK_VALUE = 65535;

function decodeBase64ToUint8(b64) {
  const bin = atob(b64);
  const out = new Uint8Array(bin.length);
  for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
  return out;
}
function decodeB64Uint16(b64) {
  const u8 = decodeBase64ToUint8(b64);
  return new Uint16Array(u8.buffer, u8.byteOffset, u8.byteLength / 2);
}
function decodePngB64ToUint16(b64) {
  return new Promise((resolve, reject) => {
    const img = new Image();
    img.onload = () => {
      try {
        const tmp = document.createElement('canvas');
        tmp.width = img.width; tmp.height = img.height;
        const tctx = tmp.getContext('2d');
        tctx.drawImage(img, 0, 0);
        const px = tctx.getImageData(0, 0, img.width, img.height).data;
        const N = img.width * img.height;
        const w = new Uint16Array(N);
        for (let i = 0; i < N; i++) w[i] = (px[i*4] << 8) | px[i*4+1];
        resolve(w);
      } catch (e) { reject(e); }
    };
    img.onerror = (e) => reject(new Error('PNG load failed'));
    img.src = 'data:image/png;base64,' + b64;
  });
}

const weights = [[null,null,null,null],[null,null,null,null],[null,null,null,null],[null,null,null,null]];
const weightsOrig = [[null,null,null,null],[null,null,null,null],[null,null,null,null],[null,null,null,null]];
let wallMask = null;

// Слой "agent priority": per-cell множители приоритета агентов (float,
// 1 = нейтрально). PRIORITY_INIT — значения из PRIORITY-блока существующего
// .txt (вшиты при генерации) либо null.
const PRIORITY_INIT = __PRIORITY_JSON__;
let priority = null;      // Float32Array(ROWS*COLS)
let priorityOrig = null;

// Слой "components": per-cell id компоненты (int ≥ 0; -1 = не назначено).
// Красится руками (op только "="), сохраняется COMPONENT-блоком в тот же .txt.
// COMPONENT_INIT — значения из COMPONENT-блока существующего .txt либо null.
// Поверх слоя рисуется граф компонент: узел = центроид, ребро = пара соседних
// клеток из разных компонент, вес ребра = число таких пар (ширина контакта).
const COMPONENT_INIT = __COMPONENT_JSON__;
let component = null;      // Int32Array(ROWS*COLS), -1 = unassigned
let componentOrig = null;
let compGraphCache = null; // {nodes: Map(id→{count,sx,sy}), edges: Map('a:b'→pairs)}
function markCompDirty() { compGraphCache = null; }

// Undo/redo. Каждое действие = {layer: 'gg'|'prio', d, a, indices: Uint32Array,
// oldVals, newVal} (+ опц. newVals для per-cell записей).
const undoStack = [];
const redoStack = [];
const MAX_UNDO = 200;

const cv = document.getElementById('cv');
const ctx = cv.getContext('2d');
const dirSel = document.getElementById('dirSel');
const actionSel = document.getElementById('actionSel');
const layerSel = document.getElementById('layerSel');
const toolSel = document.getElementById('toolSel');
const opSel = document.getElementById('opSel');
const distModeSel = document.getElementById('distModeSel');
const brushInp = document.getElementById('brush');
const info = document.getElementById('info');
const status = document.getElementById('status');

let cellSize = 16;
let viewX = 0, viewY = 0;
let panning = false, lastX = 0, lastY = 0;
let drawing = false;
let rectStartCell = null;
let forceNumbers = false;

// Distance-mode state.
//   distSrc.sources  — массив стартовых клеток [{x, y}, ...].
//   distSrc.dir      — стартовое направление (общее для всех источников).
//   distSrc.rect     — bounding box, использованный пользователем (для отрисовки
//                       жёлтой рамки и подписи).
//   distMatrix       — агрегированный результат: для каждой целевой клетки
//                       Float64Array.[cell_idx] = max расстояние, посчитанное
//                       Dijkstra'ом ОТ каждого источника. Если хотя бы из
//                       одного источника клетка недостижима — там Infinity.
//                       Семантика: «найти клетки, недостижимые хотя бы из одного
//                       источника зоны». Активно только когда tool==='distance'.
//   distJobId        — увеличивается при каждом новом запуске; promise/setTimeout-
//                       chain'ы из устаревших jobов игнорируют свой результат.
let distSrc = null;
let distMatrix = null;
let distJobId = 0;

function setStatus(s, color = '#4ade80') {
  status.textContent = s;
  status.style.color = color;
  if (s) setTimeout(() => { if (status.textContent === s) status.textContent = ''; }, 3000);
}

function isPriorityLayer() { return layerSel.value === 'priority'; }
function isComponentLayer() { return layerSel.value === 'component'; }
function activePlane() {
  if (isComponentLayer()) {
    return component;
  }
  return isPriorityLayer()
    ? priority
    : weights[parseInt(dirSel.value)][parseInt(actionSel.value)];
}
// Float-значения приоритета без длинных дробных хвостов (1.5, не 1.5000001).
function fmtPrio(v) { return String(parseFloat(Number(v).toFixed(4))); }

function resize() {
  const wrap = cv.parentElement;
  cv.width = wrap.clientWidth;
  cv.height = wrap.clientHeight;
}
window.addEventListener('resize', () => { resize(); draw(); });

function rangeOf(plane) {
  // Заблокированные клетки (BLOCK_VALUE) исключаются из min/max — иначе
  // они растягивают диапазон до 65535 и весь градиент становится плоским.
  let mn = Infinity, mx = -Infinity;
  for (let i = 0; i < plane.length; i++) {
    if (wallMask[i]) continue;
    if (plane[i] === BLOCK_VALUE) continue;
    if (plane[i] < mn) mn = plane[i];
    if (plane[i] > mx) mx = plane[i];
  }
  if (!isFinite(mn)) return [0, 1];
  return [mn, mx];
}

// Бинарная min-куча на массиве пар [dist, node]. Стандартная реализация без
// decrease-key — дубликаты пушим повторно и фильтруем по `d > dist[u]`.
function heapPush(h, dist, node) {
  h.push(dist); h.push(node);
  let i = (h.length >> 1) - 1;
  while (i > 0) {
    const p = (i - 1) >> 1;
    if (h[p << 1] <= h[i << 1]) break;
    const a = h[p << 1], b = h[(p << 1) | 1];
    h[p << 1] = h[i << 1]; h[(p << 1) | 1] = h[(i << 1) | 1];
    h[i << 1] = a; h[(i << 1) | 1] = b;
    i = p;
  }
}
function heapPop(h) {
  const topD = h[0], topN = h[1];
  const lastN = h.pop(), lastD = h.pop();
  const n = h.length >> 1;
  if (n > 0) {
    h[0] = lastD; h[1] = lastN;
    let i = 0;
    while (true) {
      const l = 2 * i + 1, r = l + 1;
      let s = i;
      if (l < n && h[l << 1] < h[s << 1]) s = l;
      if (r < n && h[r << 1] < h[s << 1]) s = r;
      if (s === i) break;
      const a = h[s << 1], b = h[(s << 1) | 1];
      h[s << 1] = h[i << 1]; h[(s << 1) | 1] = h[(i << 1) | 1];
      h[i << 1] = a; h[(i << 1) | 1] = b;
      i = s;
    }
  }
  return [topD, topN];
}

// Forward Dijkstra: расстояние ОТ source ДО каждой клетки (source может туда
// дойти за такую цену). 4 действия:
//   0 FORWARD       — переход в соседнюю клетку в направлении dir, dir сохраняется.
//   1 ROTATE        — та же клетка, dir → (dir+1) % 4.
//   2 COUNTER_ROTATE — та же клетка, dir → (dir+3) % 4.
//   3 WAIT          — self-loop, в shortest path не помогает (skip).
// Если weight[dir][a][cell] === BLOCK_VALUE — переход не существует.
// Возвращает Float64Array длины ROWS*COLS: min расстояние до (cell, *).
function computeDistancesForward(srcX, srcY, srcDir) {
  const N = ROWS * COLS;
  const totalNodes = N * 4;
  const dist = new Float64Array(totalNodes);
  for (let i = 0; i < totalNodes; i++) dist[i] = Infinity;
  const srcIdx = srcX * COLS + srcY;
  if (wallMask[srcIdx]) return null;

  const srcNode = srcIdx * 4 + srcDir;
  dist[srcNode] = 0;
  const heap = [];
  heapPush(heap, 0, srcNode);

  while (heap.length > 0) {
    const [d, u] = heapPop(heap);
    if (d > dist[u]) continue;
    const cell = (u >>> 2);
    const dir = u & 3;
    const x = (cell / COLS) | 0;
    const y = cell - x * COLS;

    // FORWARD: соседняя клетка в направлении dir. dirs: 0=E,1=S,2=W,3=N.
    {
      const w = weights[dir][0][cell];
      if (w !== BLOCK_VALUE) {
        let toX = x, toY = y;
        if (dir === 0) toY = y + 1;
        else if (dir === 1) toX = x + 1;
        else if (dir === 2) toY = y - 1;
        else toX = x - 1;
        if (toX >= 0 && toX < ROWS && toY >= 0 && toY < COLS) {
          const toIdx = toX * COLS + toY;
          if (!wallMask[toIdx]) {
            const v = u + (toIdx - cell) * 4;
            const nd = d + w;
            if (nd < dist[v]) {
              dist[v] = nd;
              heapPush(heap, nd, v);
            }
          }
        }
      }
    }
    // ROTATE CW.
    {
      const w = weights[dir][1][cell];
      if (w !== BLOCK_VALUE) {
        const v = (cell << 2) | ((dir + 1) & 3);
        const nd = d + w;
        if (nd < dist[v]) {
          dist[v] = nd;
          heapPush(heap, nd, v);
        }
      }
    }
    // COUNTER_ROTATE CCW.
    {
      const w = weights[dir][2][cell];
      if (w !== BLOCK_VALUE) {
        const v = (cell << 2) | ((dir + 3) & 3);
        const nd = d + w;
        if (nd < dist[v]) {
          dist[v] = nd;
          heapPush(heap, nd, v);
        }
      }
    }
    // WAIT — self-loop, бесполезен в shortest path. Пропускаем.
  }

  // Сворачиваем в per-cell минимум по 4 dir'ам.
  const cellDist = new Float64Array(N);
  for (let i = 0; i < N; i++) {
    let m = Infinity;
    const base = i * 4;
    for (let dr = 0; dr < 4; dr++) {
      const v = dist[base + dr];
      if (v < m) m = v;
    }
    cellDist[i] = m;
  }
  return cellDist;
}

// Backward Dijkstra: расстояние ОТ каждой клетки ДО source (агент в клетке N
// дойдёт до source за такую цену). Это семантика C++ HeuristicMatrix::build_row:
// если кто-то остался unreachable — точно тот же баг, что ловит assert в HM.
// Чтобы match с HM, сидим ВСЕ 4 dir'а source-клетки.
//
// Reverse-edge для каждого forward-edge u→v:
//   FORWARD u→v через action 0 в (u.cell, u.dir) с весом weights[u.dir][0][u.cell]:
//     u.dir == v.dir, u.cell — сосед v.cell в направлении (v.dir + 2) % 4.
//   ROTATE u→v через action 1 в u: u.dir = (v.dir - 1) mod 4, u.cell = v.cell,
//     вес weights[u.dir][1][cell].
//   COUNTER_ROTATE u→v через action 2 в u: u.dir = (v.dir + 1) mod 4, u.cell = v.cell.
function computeDistancesBackward(srcX, srcY, srcDir) {
  const N = ROWS * COLS;
  const totalNodes = N * 4;
  const dist = new Float64Array(totalNodes);
  for (let i = 0; i < totalNodes; i++) dist[i] = Infinity;
  const srcIdx = srcX * COLS + srcY;
  if (wallMask[srcIdx]) return null;

  const heap = [];
  for (let dr = 0; dr < 4; dr++) {
    dist[srcIdx * 4 + dr] = 0;
    heapPush(heap, 0, srcIdx * 4 + dr);
  }

  while (heap.length > 0) {
    const [d, u] = heapPop(heap);
    if (d > dist[u]) continue;
    const cell = (u >>> 2);
    const dir = u & 3;
    const x = (cell / COLS) | 0;
    const y = cell - x * COLS;

    // ROTATE из v в u: v.dir = (u.dir - 1) & 3 = (u.dir + 3) & 3, v.cell = u.cell.
    {
      const vDir = (dir + 3) & 3;
      const w = weights[vDir][1][cell];
      if (w !== BLOCK_VALUE) {
        const v = (cell << 2) | vDir;
        const nd = d + w;
        if (nd < dist[v]) { dist[v] = nd; heapPush(heap, nd, v); }
      }
    }
    // COUNTER_ROTATE из v в u: v.dir = (u.dir + 1) & 3, v.cell = u.cell.
    {
      const vDir = (dir + 1) & 3;
      const w = weights[vDir][2][cell];
      if (w !== BLOCK_VALUE) {
        const v = (cell << 2) | vDir;
        const nd = d + w;
        if (nd < dist[v]) { dist[v] = nd; heapPush(heap, nd, v); }
      }
    }
    // FORWARD из v в u: v.dir = u.dir, v.cell = neighbour u.cell в направлении
    // (u.dir + 2) & 3 (предшественник по forward-направлению u.dir).
    {
      let vX = x, vY = y;
      if (dir === 0) vY = y - 1;       // u.dir=EAST → v на WEST
      else if (dir === 1) vX = x - 1;  // u.dir=SOUTH → v на NORTH
      else if (dir === 2) vY = y + 1;  // u.dir=WEST → v на EAST
      else vX = x + 1;                  // u.dir=NORTH → v на SOUTH
      if (vX >= 0 && vX < ROWS && vY >= 0 && vY < COLS) {
        const vCell = vX * COLS + vY;
        if (!wallMask[vCell]) {
          const w = weights[dir][0][vCell];
          if (w !== BLOCK_VALUE) {
            const v = (vCell << 2) | dir;
            const nd = d + w;
            if (nd < dist[v]) { dist[v] = nd; heapPush(heap, nd, v); }
          }
        }
      }
    }
  }

  const cellDist = new Float64Array(N);
  for (let i = 0; i < N; i++) {
    let m = Infinity;
    const base = i * 4;
    for (let dr = 0; dr < 4; dr++) {
      const v = dist[base + dr];
      if (v < m) m = v;
    }
    cellDist[i] = m;
  }
  return cellDist;
}

// Wrapper: выбирает функцию по distModeSel.value. Backward по умолчанию
// (соответствует семантике C++ HeuristicMatrix). 'both' — max(fwd, bwd):
// клетка unreachable если хотя бы одна сторона не достигла. srcDir
// игнорируется в backward (сидят все 4 dir).
function computeDistances(srcX, srcY, srcDir) {
  const mode = distModeSel.value;
  if (mode === 'forward') return computeDistancesForward(srcX, srcY, srcDir);
  if (mode === 'backward') return computeDistancesBackward(srcX, srcY, srcDir);
  // both
  const fwd = computeDistancesForward(srcX, srcY, srcDir);
  const bwd = computeDistancesBackward(srcX, srcY, srcDir);
  if (!fwd || !bwd) return null;
  const N = ROWS * COLS;
  const out = new Float64Array(N);
  for (let i = 0; i < N; i++) {
    if (!isFinite(fwd[i]) || !isFinite(bwd[i])) out[i] = Infinity;
    else out[i] = Math.max(fwd[i], bwd[i]);
  }
  return out;
}

// Запускает Dijkstra от каждого источника в `sources`, агрегирует MAX по
// клеткам, пишет в distMatrix. Асинхронно через setTimeout chain — на больших
// зонах не блокирует UI и показывает прогресс.
//   sources: [{x, y}, ...]
//   dir:     стартовое направление (одинаковое для всех)
//   rect:    bounding box (для подписи), может быть {x0,y0,x1,y1}.
//   onDone:  callback(success: bool) после завершения.
// Если в момент завершения distJobId изменился (запустили новый job) —
// результат игнорируется.
function runZoneDistance(sources, dir, rect, onDone) {
  const myJob = ++distJobId;
  const N = ROWS * COLS;
  const result = new Float64Array(N);
  const total = sources.length;
  const t0 = performance.now();
  let i = 0;
  const PROGRESS_EVERY = 8;  // как часто yield UI и обновляем статус

  function step() {
    if (myJob !== distJobId) return;  // новый job отменил этот
    const batchEnd = Math.min(total, i + PROGRESS_EVERY);
    for (; i < batchEnd; i++) {
      const s = sources[i];
      const d = computeDistances(s.x, s.y, dir);
      if (!d) continue;
      if (i === 0) {
        // Первый источник — копируем как baseline.
        for (let j = 0; j < N; j++) result[j] = d[j];
      } else {
        for (let j = 0; j < N; j++) {
          if (!isFinite(d[j])) result[j] = Infinity;
          else if (isFinite(result[j]) && d[j] > result[j]) result[j] = d[j];
        }
      }
    }
    if (i < total) {
      setStatus(`Computing distances ${i}/${total}…`, '#facc15');
      // Yield UI: новый Dijkstra пойдёт через макротик, события успеют
      // обработаться и прогресс отобразится.
      setTimeout(step, 0);
      return;
    }
    // Готово — публикуем результат если job не устарел.
    if (myJob !== distJobId) return;
    distSrc = { sources, dir, rect: rect || null };
    distMatrix = result;
    const ms = (performance.now() - t0) | 0;
    let unreachable = 0;
    for (let j = 0; j < N; j++) {
      if (!wallMask[j] && !isFinite(result[j])) unreachable++;
    }
    const label = formatDistLabel(distSrc);
    if (unreachable > 0) {
      // Красным — это «нашлось то, что недостижимо» (главный сигнал для
      // дебага GG-блокировок).
      setStatus(`Distance from ${label} — UNREACHABLE: ${unreachable} cells (${total} src, ${ms} ms)`, '#ef4444');
    } else {
      setStatus(`Distance from ${label} — all reachable (${total} src, ${ms} ms)`, '#4ade80');
    }
    draw();
    if (onDone) onDone(true);
  }
  step();
}

// Человекочитаемая подпись источника: либо «(x,y)» для одной клетки, либо
// «zone (x0,y0)-(x1,y1) [N cells]» для прямоугольной зоны.
function formatDistLabel(src) {
  const dirGlyph = DIR_GLYPHS[src.dir];
  const mode = distModeSel.value;  // forward / backward / both
  let body;
  if (src.sources.length === 1) {
    const s = src.sources[0];
    body = `(${s.x},${s.y}) dir=${dirGlyph}`;
  } else if (src.rect) {
    const r = src.rect;
    body = `zone (${r.x0},${r.y0})-(${r.x1},${r.y1}) [${src.sources.length} cells] dir=${dirGlyph}`;
  } else {
    body = `${src.sources.length} cells dir=${dirGlyph}`;
  }
  return `${body} [${mode}]`;
}

// Если активен distance-режим — пересчитать матрицу с теми же источниками.
// Вызывается на изменение dir или весов. Запускает новый job (старый
// автоматически инвалидируется через distJobId).
function recomputeDistanceIfActive() {
  if (toolSel.value !== 'distance' || !distSrc) return;
  // Подменяем dir на текущий из dirSel (источник один и тот же, направление
  // может измениться через стрелки/селектор).
  const newDir = parseInt(dirSel.value);
  runZoneDistance(distSrc.sources, newDir, distSrc.rect, null);
}

function colorFor(w, wmin, wmax) {
  if (w === BLOCK_VALUE) return 'rgb(147,51,234)';  // violet — заблокировано
  if (wmax <= wmin) return 'rgb(221,221,221)';
  let t = (w - wmin) / (wmax - wmin);
  t = Math.max(0, Math.min(1, t));
  let r, g, b;
  if (t < 0.5) {
    const u = t * 2;
    r = Math.round(46 + (255-46)*u);
    g = Math.round(160 + (220-160)*u);
    b = 60;
  } else {
    const u = (t - 0.5) * 2;
    r = Math.round(255 + (200-255)*u);
    g = Math.round(220 + (40-220)*u);
    b = Math.round(60 + (40-60)*u);
  }
  return `rgb(${r},${g},${b})`;
}

// Детерминированный контрастный цвет компоненты: золотое сечение по hue,
// лёгкая вариация lightness чтобы соседние id с близким hue различались.
function colorForComponent(id) {
  if (id < 0) return '#333333';
  const hue = (id * 137.508) % 360;
  const light = 52 + (id % 3) * 9;
  return `hsl(${hue},70%,${light}%)`;
}

// Граф компонент: узлы = покрашенные компоненты (центроид, размер), рёбра =
// смежности (пара 4-соседних свободных клеток из РАЗНЫХ компонент), вес ребра
// = число таких пар (ширина контакта — прокси ёмкости перехода для расчёта
// заторов). O(ROWS*COLS), кэшируется до первого изменения слоя.
function buildComponentGraph() {
  const nodes = new Map();
  const edges = new Map();
  for (let x = 0; x < ROWS; x++) {
    for (let y = 0; y < COLS; y++) {
      const idx = x * COLS + y;
      if (wallMask[idx]) continue;
      const c = component[idx];
      if (c < 0) continue;
      let n = nodes.get(c);
      if (!n) { n = { count: 0, sx: 0, sy: 0 }; nodes.set(c, n); }
      n.count++; n.sx += x; n.sy += y;
      if (y + 1 < COLS && !wallMask[idx + 1]) {
        const c2 = component[idx + 1];
        if (c2 >= 0 && c2 !== c) {
          const key = c < c2 ? c + ':' + c2 : c2 + ':' + c;
          edges.set(key, (edges.get(key) || 0) + 1);
        }
      }
      if (x + 1 < ROWS && !wallMask[idx + COLS]) {
        const c2 = component[idx + COLS];
        if (c2 >= 0 && c2 !== c) {
          const key = c < c2 ? c + ':' + c2 : c2 + ':' + c;
          edges.set(key, (edges.get(key) || 0) + 1);
        }
      }
    }
  }
  return { nodes, edges };
}

function drawComponentGraph() {
  if (!compGraphCache) compGraphCache = buildComponentGraph();
  const nodes = compGraphCache.nodes;
  const edges = compGraphCache.edges;
  if (nodes.size === 0) return;
  const centers = new Map();
  for (const [id, n] of nodes) {
    centers.set(id, {
      px: viewX + (n.sy / n.count + 0.5) * cellSize,
      py: viewY + (n.sx / n.count + 0.5) * cellSize,
    });
  }
  ctx.save();
  const labelEdges = cellSize >= 2;
  for (const [key, pairs] of edges) {
    const ids = key.split(':');
    const pa = centers.get(parseInt(ids[0]));
    const pb = centers.get(parseInt(ids[1]));
    if (!pa || !pb) continue;
    ctx.strokeStyle = 'rgba(255,255,255,0.75)';
    ctx.lineWidth = Math.min(8, 1 + Math.sqrt(pairs));
    ctx.beginPath();
    ctx.moveTo(pa.px, pa.py);
    ctx.lineTo(pb.px, pb.py);
    ctx.stroke();
    if (labelEdges) {
      const mx = (pa.px + pb.px) / 2, my = (pa.py + pb.py) / 2;
      const label = String(pairs);
      ctx.font = 'bold 10px monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      const halfW = 5 + 3 * label.length;
      ctx.fillStyle = 'rgba(0,0,0,0.85)';
      ctx.fillRect(mx - halfW, my - 7, halfW * 2, 14);
      ctx.fillStyle = '#facc15';
      ctx.fillText(label, mx, my);
    }
  }
  const radius = Math.max(7, Math.min(18, cellSize * 0.8));
  for (const [id] of nodes) {
    const p = centers.get(id);
    ctx.fillStyle = colorForComponent(id);
    ctx.strokeStyle = '#000';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(p.px, p.py, radius, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    ctx.font = `bold ${Math.max(9, Math.floor(radius * 0.9))}px monospace`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = '#000';
    ctx.fillText(String(id), p.px, p.py);
  }
  ctx.restore();
}

let currentRect = null;  // {x0, y0, x1, y1}

function draw() {
  const d = parseInt(dirSel.value);
  const a = parseInt(actionSel.value);
  const prioLayer = isPriorityLayer();
  const compLayer = isComponentLayer();
  const w = compLayer ? component : (prioLayer ? priority : weights[d][a]);
  if (!w) return;

  const distanceMode = (toolSel.value === 'distance' && distMatrix);
  const [wmin, wmax] = distanceMode ? distRange() : (compLayer ? [0, 0] : rangeOf(w));

  ctx.fillStyle = '#1a1a1a';
  ctx.fillRect(0, 0, cv.width, cv.height);

  const xMin = Math.max(0, Math.floor(-viewY / cellSize));
  const xMax = Math.min(ROWS, Math.ceil((cv.height - viewY) / cellSize));
  const yMin = Math.max(0, Math.floor(-viewX / cellSize));
  const yMax = Math.min(COLS, Math.ceil((cv.width - viewX) / cellSize));

  // Числа рисуем только если cellSize достаточно большой (т.е. карта
  // прозумлена). На zoom-out при cellSize<22 fillText на десятках тысяч
  // клеток вешает рендер. forceNumbers (N) подавляет лимит, но дополнительно
  // проверяем video-window cap = 4000 видимых клеток, чтобы и Force numbers
  // не лагал на больших картах.
  const visibleCells = Math.max(0, (xMax - xMin)) * Math.max(0, (yMax - yMin));
  const NUMBERS_MIN_CELL_PX = 22;
  const NUMBERS_MAX_VISIBLE = 4000;
  const showNumbers = (forceNumbers || cellSize >= NUMBERS_MIN_CELL_PX)
                       && visibleCells <= NUMBERS_MAX_VISIBLE;
  const fontSize = Math.max(7, Math.floor(cellSize * 0.45));
  if (showNumbers) {
    ctx.font = `${fontSize}px monospace`;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
  }

  for (let x = xMin; x < xMax; x++) {
    for (let y = yMin; y < yMax; y++) {
      const idx = x * COLS + y;
      const cx = viewX + y * cellSize;
      const cy = viewY + x * cellSize;
      let cellColor;
      if (wallMask[idx]) {
        cellColor = '#222222';
      } else if (distanceMode) {
        const dv = distMatrix[idx];
        // Недостижимые клетки в distance-режиме — это всегда следствие
        // блокировок на инцидентных edges (или физической изоляции). Рисуем
        // их тем же фиолетовым, что и заблокированные клетки в paint-режиме —
        // визуально семантика совпадает («туда нельзя»).
        cellColor = isFinite(dv) ? colorFor(dv, wmin, wmax) : 'rgb(147,51,234)';
      } else if (compLayer) {
        cellColor = colorForComponent(w[idx]);
      } else {
        cellColor = colorFor(w[idx], wmin, wmax);
      }
      ctx.fillStyle = cellColor;
      ctx.fillRect(cx, cy, cellSize, cellSize);
      if (cellSize >= 4 && !wallMask[idx]) {
        ctx.strokeStyle = 'rgba(0,0,0,0.15)';
        ctx.lineWidth = 0.5;
        ctx.strokeRect(cx, cy, cellSize, cellSize);
      }
      if (showNumbers && !wallMask[idx]) {
        ctx.fillStyle = (compLayer && w[idx] < 0) ? '#888' : 'black';
        let txt;
        if (distanceMode) {
          const dv = distMatrix[idx];
          // ✕ для unreachable — то же обозначение, что и для blocked в
          // paint-режиме (там тоже ✕ вместо 65535).
          txt = isFinite(dv) ? String(dv) : '✕';
        } else if (compLayer) {
          txt = (w[idx] < 0) ? '·' : String(w[idx]);
        } else if (prioLayer) {
          txt = fmtPrio(w[idx]);
        } else {
          // На заблокированных клетках вместо 65535 показываем «✕» — крупная
          // цифра внутри маленькой ячейки нечитабельна, символ нагляднее.
          txt = (w[idx] === BLOCK_VALUE) ? '✕' : String(w[idx]);
        }
        ctx.fillText(txt, cx + cellSize/2, cy + cellSize/2);
      }
    }
  }

  if (compLayer && document.getElementById('compGraphChk').checked) {
    drawComponentGraph();
  }

  if (currentRect) {
    const [x0, y0, x1, y1] = [
      Math.min(currentRect.x0, currentRect.x1),
      Math.min(currentRect.y0, currentRect.y1),
      Math.max(currentRect.x0, currentRect.x1),
      Math.max(currentRect.y0, currentRect.y1),
    ];
    ctx.strokeStyle = '#ffd60a';
    ctx.lineWidth = 2;
    ctx.strokeRect(viewX + y0 * cellSize, viewY + x0 * cellSize,
                   (y1 - y0 + 1) * cellSize, (x1 - x0 + 1) * cellSize);
  }

  // В distance-режиме обводим источник(и) жёлтой рамкой. Для одной клетки
  // — рамка вокруг неё; для зоны — bounding box.
  if (distanceMode && distSrc) {
    const r = distSrc.rect || (distSrc.sources.length === 1
      ? { x0: distSrc.sources[0].x, y0: distSrc.sources[0].y,
          x1: distSrc.sources[0].x, y1: distSrc.sources[0].y }
      : null);
    if (r) {
      const sx = viewX + r.y0 * cellSize;
      const sy = viewY + r.x0 * cellSize;
      const rw = (r.y1 - r.y0 + 1) * cellSize;
      const rh = (r.x1 - r.x0 + 1) * cellSize;
      ctx.strokeStyle = '#facc15';
      ctx.lineWidth = Math.max(2, cellSize * 0.18);
      ctx.strokeRect(sx, sy, rw, rh);
    }
  }

  // Считаем сколько клеток заблокировано в текущей паре (для info-bar).
  // На priority/component-слоях block-семантики нет.
  let blockedCount = 0;
  if (!prioLayer && !compLayer) {
    for (let i = 0; i < w.length; i++) {
      if (!wallMask[i] && w[i] === BLOCK_VALUE) blockedCount++;
    }
  }

  let numHint = '';
  if (showNumbers) {
    numHint = '';
  } else if (cellSize < NUMBERS_MIN_CELL_PX) {
    numHint = '  (zoom for numbers)';
  } else if (visibleCells > NUMBERS_MAX_VISIBLE) {
    numHint = '  (numbers hidden: too many cells visible)';
  }
  const blockedHint = blockedCount > 0 ? `  |  blocked ${blockedCount}` : '';
  if (distanceMode) {
    let unreachable = 0;
    for (let i = 0; i < distMatrix.length; i++) {
      if (!wallMask[i] && !isFinite(distMatrix[i])) unreachable++;
    }
    const unreachHint = unreachable > 0 ? `  |  UNREACHABLE ${unreachable}` : '';
    info.textContent =
      `distance from ${formatDistLabel(distSrc)}  |  ` +
      `max-range [${wmin}, ${wmax}]${unreachHint}  |  ` +
      `cellSize ${cellSize.toFixed(1)}px  |  tool=distance` + numHint;
  } else if (compLayer) {
    if (!compGraphCache) compGraphCache = buildComponentGraph();
    let unassigned = 0;
    for (let i = 0; i < w.length; i++) {
      if (!wallMask[i] && w[i] < 0) unassigned++;
    }
    info.textContent = `layer=components #  |  ` +
      `comps ${compGraphCache.nodes.size}  edges ${compGraphCache.edges.size}  |  ` +
      `unassigned ${unassigned}  |  ` +
      `cellSize ${cellSize.toFixed(1)}px  |  ` +
      `tool=${toolSel.value}  brush=${brushInp.value}` + numHint;
  } else if (prioLayer) {
    let marked = 0;
    for (let i = 0; i < w.length; i++) {
      if (!wallMask[i] && w[i] !== 1) marked++;
    }
    info.textContent = `layer=agent priority ×  |  ` +
      `range [${fmtPrio(wmin)}, ${fmtPrio(wmax)}]  |  marked ${marked}  |  ` +
      `cellSize ${cellSize.toFixed(1)}px  |  ` +
      `tool=${toolSel.value}  brush=${brushInp.value}` + numHint;
  } else {
    info.textContent = `dir=${DIR_GLYPHS[d]}  action=${ACTION_GLYPHS[a]}  |  ` +
      `weight range [${wmin}, ${wmax}]${blockedHint}  |  ` +
      `cellSize ${cellSize.toFixed(1)}px  |  ` +
      `tool=${toolSel.value}  brush=${brushInp.value}` + numHint;
  }
}

// Min/max по distMatrix, исключая стены и Infinity (unreachable).
function distRange() {
  let mn = Infinity, mx = -Infinity;
  for (let i = 0; i < distMatrix.length; i++) {
    if (wallMask[i]) continue;
    const v = distMatrix[i];
    if (!isFinite(v)) continue;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
  }
  if (!isFinite(mn)) return [0, 1];
  return [mn, mx];
}

dirSel.addEventListener('change', () => { recomputeDistanceIfActive(); draw(); });
actionSel.addEventListener('change', draw);
layerSel.addEventListener('change', () => {
  // priority — float-слой: дробный шаг кисти и без Uint16-потолка.
  // component — int-слой: шаг 1, min -1 (кисть -1 = стереть назначение).
  document.getElementById('compGraphLbl').style.display = isComponentLayer() ? '' : 'none';
  if (isPriorityLayer()) {
    brushInp.step = '0.1';
    brushInp.min = '0';
    brushInp.removeAttribute('max');
    if (!(parseFloat(brushInp.value) > 0)) brushInp.value = '10';
  } else if (isComponentLayer()) {
    brushInp.step = '1';
    brushInp.min = '-1';
    brushInp.removeAttribute('max');
    const v = parseInt(brushInp.value);
    if (!Number.isFinite(v) || v < -1 || v > 100000) brushInp.value = '0';
  } else {
    brushInp.step = '1';
    brushInp.min = '0';
    brushInp.max = '65535';
  }
  syncBrushDisabled();
  draw();
});
document.getElementById('compGraphChk').addEventListener('change', draw);
toolSel.addEventListener('change', () => {
  // При выходе из distance-режима очищаем сохранённую матрицу/источник, чтобы
  // следующий заход не отрисовывал stale heatmap.
  if (toolSel.value !== 'distance') {
    distMatrix = null;
    distSrc = null;
  }
  draw();
});
opSel.addEventListener('change', () => { syncBrushDisabled(); draw(); });
distModeSel.addEventListener('change', () => { recomputeDistanceIfActive(); draw(); });
brushInp.addEventListener('input', draw);

// brush input неактивен в режиме block — значение игнорируется, поэтому
// делаем поле тусклым, чтобы UX подсказывал.
function syncBrushDisabled() {
  const blocking = (opSel.value === 'block');
  brushInp.disabled = blocking;
  brushInp.style.opacity = blocking ? '0.4' : '1';
}

// Применяет brush к старому весу с учётом текущей операции.
// = (set):    newVal = brush
// + (add):    newVal = clamp(old + brush, 0, 65535)  (brush может быть отрицательным)
// * (mul):    newVal = clamp(round(old * brush_float), 0, 65535)
//   (для mul brush трактуется как множитель: 1 = no-op, 2 = удвоить,
//    0.5 = половина; pasrsing через parseFloat(brushInp.value).)
// ✕ (block):  newVal = BLOCK_VALUE (=65535) независимо от brush — клетка
//             помечается как полностью заблокированная (рисуется фиолетовым,
//             планировщик увидит запредельную стоимость).
function applyOp(oldVal, brushNum, op) {
  if (op === 'block') {
    return BLOCK_VALUE;
  }
  if (op === 'add') {
    let v = oldVal + brushNum;
    if (v < 0) v = 0;
    if (v > 65535) v = 65535;
    return v | 0;
  }
  if (op === 'mul') {
    let v = Math.round(oldVal * brushNum);
    if (v < 0) v = 0;
    if (v > 65535) v = 65535;
    return v | 0;
  }
  // set (default)
  let v = brushNum | 0;
  if (v < 0) v = 0;
  if (v > 65535) v = 65535;
  return v;
}

// Тот же набор операций для priority-слоя: float без round/65535-clamp,
// нижняя граница 0 (отрицательный множитель приоритета не имеет смысла).
// block на этом слое запрещён (гейт в вызывающих).
function applyOpPrio(oldVal, brushNum, op) {
  let v = brushNum;
  if (op === 'add') v = oldVal + brushNum;
  else if (op === 'mul') v = oldVal * brushNum;
  if (!Number.isFinite(v) || v < 0) v = 0;
  return Math.fround(v);
}

// component-слой: только "=" (гейт в вызывающих), int ≥ -1.
// -1 = стереть назначение (клетка вне графа компонент).
function applyOpComp(brushNum) {
  let v = Math.round(brushNum);
  if (!Number.isFinite(v) || v < -1) v = -1;
  return v | 0;
}

function pixelToCell(px, py) {
  const x = Math.floor((py - viewY) / cellSize);
  const y = Math.floor((px - viewX) / cellSize);
  if (x < 0 || x >= ROWS || y < 0 || y >= COLS) return null;
  return { x, y };
}

function applyAction(d, a, indices, newVal) {
  const prioLayer = isPriorityLayer();
  const compLayer = isComponentLayer();
  const w = activePlane();
  const oldVals = compLayer ? new Int32Array(indices.length)
    : (prioLayer ? new Float32Array(indices.length) : new Uint16Array(indices.length));
  for (let i = 0; i < indices.length; i++) {
    oldVals[i] = w[indices[i]];
    w[indices[i]] = newVal;
  }
  undoStack.push({ layer: compLayer ? 'comp' : (prioLayer ? 'prio' : 'gg'), d, a, indices, oldVals, newVal });
  if (undoStack.length > MAX_UNDO) undoStack.shift();
  redoStack.length = 0;
  if (compLayer) markCompDirty();
  recomputeDistanceIfActive();
  draw();
}

function switchViewToAction(act) {
  // Switch view to the affected layer/pair so the user sees what's reverting.
  if (act.layer === 'comp') {
    layerSel.value = 'component';
  } else if (act.layer === 'prio') {
    layerSel.value = 'priority';
  } else {
    layerSel.value = 'gg';
    dirSel.value = String(act.d); actionSel.value = String(act.a);
  }
  layerSel.dispatchEvent(new Event('change'));
}
function actionLabel(act) {
  if (act.layer === 'comp') return 'layer=components';
  return act.layer === 'prio' ? 'layer=priority' : `dir=${act.d} action=${act.a}`;
}
function planeOfAction(act) {
  if (act.layer === 'comp') return component;
  return (act.layer === 'prio') ? priority : weights[act.d][act.a];
}
function undo() {
  const act = undoStack.pop();
  if (!act) return;
  const w = planeOfAction(act);
  for (let i = 0; i < act.indices.length; i++) w[act.indices[i]] = act.oldVals[i];
  redoStack.push(act);
  if (act.layer === 'comp') markCompDirty();
  switchViewToAction(act);
  recomputeDistanceIfActive();
  draw();
  setStatus(`Undo: ${actionLabel(act)} (${act.indices.length} cells)`);
}
function redo() {
  const act = redoStack.pop();
  if (!act) return;
  const w = planeOfAction(act);
  // Если record содержит per-cell newVals (rect-fill с add/mul), применяем
  // их; иначе — uniform newVal (старые paintCell-actions).
  if (act.newVals) {
    for (let i = 0; i < act.indices.length; i++) w[act.indices[i]] = act.newVals[i];
  } else {
    for (let i = 0; i < act.indices.length; i++) w[act.indices[i]] = act.newVal;
  }
  undoStack.push(act);
  if (act.layer === 'comp') markCompDirty();
  switchViewToAction(act);
  recomputeDistanceIfActive();
  draw();
  setStatus(`Redo: ${actionLabel(act)}`);
}

cv.addEventListener('mousedown', (e) => {
  const tool = toolSel.value;
  // Pan: явный tool=pan, средняя кнопка мыши, или Cmd/Ctrl+drag.
  if (tool === 'pan' || e.button === 1 || e.metaKey || e.ctrlKey) {
    panning = true;
    cv.classList.add('panning');
    lastX = e.clientX; lastY = e.clientY;
    return;
  }
  const rect = cv.getBoundingClientRect();
  const cell = pixelToCell(e.clientX - rect.left, e.clientY - rect.top);
  if (!cell) return;
  const d = parseInt(dirSel.value), a = parseInt(actionSel.value);
  const idx = cell.x * COLS + cell.y;

  if (tool === 'pick') {
    if (wallMask[idx]) return;
    const picked = activePlane()[idx];
    brushInp.value = isPriorityLayer() ? fmtPrio(picked) : String(picked);
    const pickedKind = isComponentLayer() ? 'component' : (isPriorityLayer() ? 'priority' : 'weight');
    setStatus(`Picked ${pickedKind} ${brushInp.value} at (${cell.x},${cell.y})`);
    draw();
    return;
  }

  if (tool === 'distance') {
    if (wallMask[idx]) return;
    // Начинаем выделение зоны: одиночный клик на mouseup даст rect=(cell,cell)
    // → один источник, ровно тот же эффект что и старый single-click flow.
    // Drag даёт настоящий rect → MAX-агрегация по нескольким источникам.
    rectStartCell = cell;
    currentRect = { x0: cell.x, y0: cell.y, x1: cell.x, y1: cell.y };
    draw();
    return;
  }

  // Дефолт: drag → rect-fill (выделение прямоугольника). Shift+drag → paint
  // (пиксельная заливка по drag'у). Это инверсия классических редакторов:
  // в нашем UC чаще нужно закрашивать регионы, а не отдельные клетки.
  const usePaint = (tool === 'paint' && e.shiftKey);
  if (usePaint) {
    if (wallMask[idx]) return;
    drawing = true;
    paintCell(cell.x, cell.y);
  } else {
    // tool='rect' или tool='paint' без Shift — обоим даём rect-fill.
    rectStartCell = cell;
    currentRect = { x0: cell.x, y0: cell.y, x1: cell.x, y1: cell.y };
    draw();
  }
});

function paintCell(x, y) {
  const d = parseInt(dirSel.value), a = parseInt(actionSel.value);
  const idx = x * COLS + y;
  if (wallMask[idx]) return;
  const op = opSel.value;
  const prioLayer = isPriorityLayer();
  const compLayer = isComponentLayer();
  if (prioLayer && op === 'block') {
    setStatus('block не применим к priority-слою', '#ef4444');
    return;
  }
  if (compLayer && op !== 'set') {
    setStatus('components: только op "=" (set)', '#ef4444');
    return;
  }
  // priority-слой всегда float; на gg mul использует parseFloat (например
  // 1.5×), set/add — целочисленные.
  const brushNum = (prioLayer || op === 'mul')
    ? (parseFloat(brushInp.value) || 0)
    : (parseInt(brushInp.value) || 0);
  const plane = activePlane();
  const oldVal = plane[idx];
  const newVal = compLayer ? applyOpComp(brushNum)
    : (prioLayer ? applyOpPrio(oldVal, brushNum, op) : applyOp(oldVal, brushNum, op));
  if (oldVal === newVal) return;
  // applyAction поддерживает только uniform newVal на все indices, поэтому
  // для одной клетки этого хватает; rect-fill ниже сам выбирает per-cell.
  applyAction(d, a, new Uint32Array([idx]), newVal);
}

window.addEventListener('mousemove', (e) => {
  const rect = cv.getBoundingClientRect();
  const px = e.clientX - rect.left, py = e.clientY - rect.top;
  if (panning) {
    viewX += e.clientX - lastX;
    viewY += e.clientY - lastY;
    lastX = e.clientX; lastY = e.clientY;
    draw();
    return;
  }
  const cell = pixelToCell(px, py);
  if (drawing && cell) paintCell(cell.x, cell.y);
  if (rectStartCell && cell) {
    currentRect = { x0: rectStartCell.x, y0: rectStartCell.y, x1: cell.x, y1: cell.y };
    draw();
  }
});

window.addEventListener('mouseup', (e) => {
  if (panning) {
    panning = false;
    cv.classList.remove('panning');
  }
  if (drawing) drawing = false;
  // Distance-режим: rect стал зоной источников. Один клик → 1 источник
  // (старый flow), drag → много источников и MAX-агрегация.
  if (toolSel.value === 'distance' && rectStartCell && currentRect) {
    const d = parseInt(dirSel.value);
    const x0 = Math.min(currentRect.x0, currentRect.x1);
    const x1 = Math.max(currentRect.x0, currentRect.x1);
    const y0 = Math.min(currentRect.y0, currentRect.y1);
    const y1 = Math.max(currentRect.y0, currentRect.y1);
    const sources = [];
    for (let x = x0; x <= x1; x++) {
      for (let y = y0; y <= y1; y++) {
        if (!wallMask[x * COLS + y]) sources.push({ x, y });
      }
    }
    rectStartCell = null;
    currentRect = null;
    if (sources.length === 0) {
      setStatus('Distance: no free cells in selected area', '#ef4444');
      draw();
      return;
    }
    const rect = { x0, y0, x1, y1 };
    if (sources.length === 1) {
      setStatus(`Computing distance from (${sources[0].x},${sources[0].y})…`, '#facc15');
    } else {
      setStatus(`Computing distance from ${sources.length} sources (MAX-agg)…`, '#facc15');
    }
    // setTimeout(0) даёт UI отрисовать «computing…» до запуска тяжёлых
    // Dijkstra-ов. runZoneDistance дальше сам через setTimeout chain
    // обновляет прогресс между источниками.
    setTimeout(() => runZoneDistance(sources, d, rect, null), 0);
    return;
  }
  if (rectStartCell && currentRect) {
    const d = parseInt(dirSel.value), a = parseInt(actionSel.value);
    const op = opSel.value;
    const prioLayer = isPriorityLayer();
    const compLayer = isComponentLayer();
    if (prioLayer && op === 'block') {
      setStatus('block не применим к priority-слою', '#ef4444');
      rectStartCell = null;
      currentRect = null;
      draw();
      return;
    }
    if (compLayer && op !== 'set') {
      setStatus('components: только op "=" (set)', '#ef4444');
      rectStartCell = null;
      currentRect = null;
      draw();
      return;
    }
    const brushNum = (prioLayer || op === 'mul')
      ? (parseFloat(brushInp.value) || 0)
      : (parseInt(brushInp.value) || 0);
    const x0 = Math.min(currentRect.x0, currentRect.x1);
    const x1 = Math.max(currentRect.x0, currentRect.x1);
    const y0 = Math.min(currentRect.y0, currentRect.y1);
    const y1 = Math.max(currentRect.y0, currentRect.y1);
    // Для add/mul newVal зависит от oldVal в каждой клетке, поэтому
    // применяем сразу, минуя applyAction (тот хранит uniform newVal).
    // Записываем композитный undo-record с per-cell oldVals и newVals.
    const indices = [];
    const oldVals = [];
    const newVals = [];
    const w = activePlane();
    for (let x = x0; x <= x1; x++) {
      for (let y = y0; y <= y1; y++) {
        const idx = x * COLS + y;
        if (wallMask[idx]) continue;
        const oldVal = w[idx];
        const newVal = compLayer ? applyOpComp(brushNum)
          : (prioLayer ? applyOpPrio(oldVal, brushNum, op) : applyOp(oldVal, brushNum, op));
        if (oldVal === newVal) continue;
        indices.push(idx);
        oldVals.push(oldVal);
        newVals.push(newVal);
      }
    }
    if (indices.length > 0) {
      const idxArr = new Uint32Array(indices);
      const oldArr = compLayer ? new Int32Array(oldVals)
        : (prioLayer ? new Float32Array(oldVals) : new Uint16Array(oldVals));
      const newArr = compLayer ? new Int32Array(newVals)
        : (prioLayer ? new Float32Array(newVals) : new Uint16Array(newVals));
      // Применяем in-place.
      for (let i = 0; i < idxArr.length; i++) w[idxArr[i]] = newArr[i];
      // Push undo entry с per-cell newVals (sentinel newVal=-1 → undo/redo
      // используют newVals из record вместо uniform).
      undoStack.push({ layer: compLayer ? 'comp' : (prioLayer ? 'prio' : 'gg'), d, a, indices: idxArr, oldVals: oldArr, newVal: -1, newVals: newArr });
      if (undoStack.length > MAX_UNDO) undoStack.shift();
      redoStack.length = 0;
      if (compLayer) markCompDirty();
      if (op === 'block') {
        setStatus(`Blocked ${indices.length} cells (✕)`);
      } else {
        const opSym = op === 'add' ? '+' : (op === 'mul' ? '×' : '=');
        setStatus(`${indices.length} cells: ${opSym} ${brushNum}`);
      }
      recomputeDistanceIfActive();
    }
    rectStartCell = null;
    currentRect = null;
    draw();
  }
});

cv.addEventListener('wheel', (e) => {
  e.preventDefault();
  const factor = Math.exp(-e.deltaY * 0.0015);
  const newSize = Math.max(0.5, Math.min(120, cellSize * factor));
  const rect = cv.getBoundingClientRect();
  const mx = e.clientX - rect.left;
  const my = e.clientY - rect.top;
  const ratio = newSize / cellSize;
  viewX = mx - (mx - viewX) * ratio;
  viewY = my - (my - viewY) * ratio;
  cellSize = newSize;
  draw();
}, { passive: false });

// ── Плавный WASD/ЦФЫВ pan через requestAnimationFrame с акселерацией ──────
// e.code (KeyW/KeyA/KeyS/KeyD) не зависит от раскладки → на ЦФЫВ работает.
// Чем дольше зажата клавиша, тем быстрее едет карта: multiplier плавно
// растёт от 1× до PAN_MAX_BOOST за PAN_BOOST_TIME_MS миллисекунд.
const heldKeys = new Map();   // code → timestamp начала зажатия
let panRafId = null, lastPanT = 0;
const PAN_BOOST_TIME_MS = 2000;  // время до максимального ускорения
const PAN_MAX_BOOST = 15.0;       // максимальный множитель скорости
function panBaseSpeed() {
  // Базовая скорость pan в px/сек: ~12 cellSize в секунду, в пределах [400, 1500].
  return Math.max(400, Math.min(1500, cellSize * 12));
}
function panBoost(now) {
  // Возвращает множитель [1, PAN_MAX_BOOST] по самой свежей нажатой клавише.
  // (Если две клавиши: ускоряемся по той, что зажата дольше.)
  let oldest = now;
  for (const t of heldKeys.values()) if (t < oldest) oldest = t;
  const heldMs = now - oldest;
  const t = Math.min(1.0, heldMs / PAN_BOOST_TIME_MS);
  return 1.0 + (PAN_MAX_BOOST - 1.0) * t;
}
function panTick(t) {
  if (heldKeys.size === 0) { panRafId = null; return; }
  if (lastPanT === 0) lastPanT = t;
  const dt = (t - lastPanT) / 1000.0;
  lastPanT = t;
  const now = performance.now();
  const step = panBaseSpeed() * panBoost(now) * dt;
  let dx = 0, dy = 0;
  if (heldKeys.has('KeyW')) dy += step;
  if (heldKeys.has('KeyS')) dy -= step;
  if (heldKeys.has('KeyA')) dx += step;
  if (heldKeys.has('KeyD')) dx -= step;
  if (dx !== 0 || dy !== 0) {
    viewX += dx;
    viewY += dy;
    draw();
  }
  panRafId = requestAnimationFrame(panTick);
}
function ensurePanRaf() {
  if (panRafId === null && heldKeys.size > 0) {
    lastPanT = 0;
    panRafId = requestAnimationFrame(panTick);
  }
}
function zoomBy(factor) {
  const newSize = Math.max(0.5, Math.min(120, cellSize * factor));
  // Зум вокруг центра видимой области.
  const cx = cv.width / 2, cy = cv.height / 2;
  const ratio = newSize / cellSize;
  viewX = cx - (cx - viewX) * ratio;
  viewY = cy - (cy - viewY) * ratio;
  cellSize = newSize;
  draw();
}

window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT' || e.target.tagName === 'TEXTAREA') return;
  if ((e.ctrlKey || e.metaKey) && e.key === 's') { e.preventDefault(); save(); return; }
  if ((e.ctrlKey || e.metaKey) && e.key === 'z') {
    e.preventDefault();
    if (e.shiftKey) redo(); else undo();
    return;
  }
  // WASD/ЦФЫВ pan через e.code (раскладко-независимо).
  // Сохраняем timestamp начала зажатия для акселерации (см. panBoost).
  // e.repeat (auto-repeat OS-level) игнорируем — мы сами рулим скоростью через RAF.
  if (e.code === 'KeyW' || e.code === 'KeyA' || e.code === 'KeyS' || e.code === 'KeyD') {
    if (!heldKeys.has(e.code)) heldKeys.set(e.code, performance.now());
    ensurePanRaf();
    e.preventDefault();
    return;
  }
  if (e.key === 'ArrowRight') { dirSel.selectedIndex = (dirSel.selectedIndex + 1) % 4; draw(); e.preventDefault(); }
  else if (e.key === 'ArrowLeft') { dirSel.selectedIndex = (dirSel.selectedIndex + 3) % 4; draw(); e.preventDefault(); }
  else if (e.key === 'ArrowDown') { actionSel.selectedIndex = (actionSel.selectedIndex + 1) % 4; draw(); e.preventDefault(); }
  else if (e.key === 'ArrowUp') { actionSel.selectedIndex = (actionSel.selectedIndex + 3) % 4; draw(); e.preventDefault(); }
  else if (e.code === 'KeyR') resetView();
  else if (e.code === 'KeyN') { forceNumbers = !forceNumbers; draw(); }
  // +/- zoom.
  else if (e.key === '+' || e.key === '=') { zoomBy(1.25); e.preventDefault(); }
  else if (e.key === '-' || e.key === '_') { zoomBy(1 / 1.25); e.preventDefault(); }
});
window.addEventListener('keyup', (e) => {
  if (heldKeys.has(e.code)) heldKeys.delete(e.code);
});
window.addEventListener('blur', () => { heldKeys.clear(); });

document.getElementById('resetBtn').onclick = () => resetView();
document.getElementById('numBtn').onclick = () => { forceNumbers = !forceNumbers; draw(); };
document.getElementById('undoBtn').onclick = undo;
document.getElementById('redoBtn').onclick = redo;
document.getElementById('resetPairBtn').onclick = () => {
  if (isComponentLayer()) {
    const indices = [];
    const oldVals = [];
    const newVals = [];
    for (let i = 0; i < component.length; i++) {
      if (component[i] !== componentOrig[i]) {
        indices.push(i);
        oldVals.push(component[i]);
        newVals.push(componentOrig[i]);
      }
    }
    if (indices.length === 0) { setStatus('Components layer already at original'); return; }
    const idxArr = new Uint32Array(indices);
    const oldArr = new Int32Array(oldVals);
    const newArr = new Int32Array(newVals);
    for (let i = 0; i < idxArr.length; i++) component[idxArr[i]] = newArr[i];
    undoStack.push({ layer: 'comp', d: 0, a: 0, indices: idxArr, oldVals: oldArr, newVal: -1, newVals: newArr });
    redoStack.length = 0;
    markCompDirty();
    setStatus(`Reset components: ${indices.length} cells back to original`);
    draw();
    return;
  }
  if (isPriorityLayer()) {
    const indices = [];
    const oldVals = [];
    const newVals = [];
    for (let i = 0; i < priority.length; i++) {
      if (priority[i] !== priorityOrig[i]) {
        indices.push(i);
        oldVals.push(priority[i]);
        newVals.push(priorityOrig[i]);
      }
    }
    if (indices.length === 0) { setStatus('Priority layer already at original'); return; }
    const idxArr = new Uint32Array(indices);
    const oldArr = new Float32Array(oldVals);
    const newArr = new Float32Array(newVals);
    for (let i = 0; i < idxArr.length; i++) priority[idxArr[i]] = newArr[i];
    undoStack.push({ layer: 'prio', d: 0, a: 0, indices: idxArr, oldVals: oldArr, newVal: -1, newVals: newArr });
    redoStack.length = 0;
    setStatus(`Reset priority: ${indices.length} cells back to original`);
    draw();
    return;
  }
  const d = parseInt(dirSel.value), a = parseInt(actionSel.value);
  const orig = weightsOrig[d][a];
  const cur = weights[d][a];
  const indices = [];
  const oldVals = [];
  for (let i = 0; i < cur.length; i++) {
    if (cur[i] !== orig[i]) {
      indices.push(i);
      oldVals.push(cur[i]);
    }
  }
  if (indices.length === 0) { setStatus('Pair already at original'); return; }
  // Multi-cell action with per-cell newVal — split into single-cell undo entries.
  const idxArr = new Uint32Array(indices);
  const oldArr = new Uint16Array(oldVals);
  const newArr = new Uint16Array(idxArr.length);
  for (let i = 0; i < idxArr.length; i++) {
    newArr[i] = orig[idxArr[i]];
    cur[idxArr[i]] = orig[idxArr[i]];
  }
  // Single composite action for undo/redo: per-cell newVals обязательны —
  // redo с голым сентинелом newVal=-1 заливал бы 65535 (BLOCK) во все клетки.
  undoStack.push({
    layer: 'gg', d, a, indices: idxArr, oldVals: oldArr,
    newVal: -1, newVals: newArr,
  });
  redoStack.length = 0;
  setStatus(`Reset pair: ${indices.length} cells back to original`);
  recomputeDistanceIfActive();
  draw();
};
document.getElementById('resetAllBtn').onclick = () => {
  if (!confirm('Reset ALL 16 pairs + priority + components to original?')) return;
  for (let d = 0; d < 4; d++) for (let a = 0; a < 4; a++) {
    weights[d][a] = new Uint16Array(weightsOrig[d][a]);
  }
  priority = new Float32Array(priorityOrig);
  component = new Int32Array(componentOrig);
  markCompDirty();
  undoStack.length = 0; redoStack.length = 0;
  setStatus('All pairs + priority + components reset');
  recomputeDistanceIfActive();
  draw();
};
document.getElementById('saveBtn').onclick = () => { save(); };
document.getElementById('saveAsBtn').onclick = () => { save(true); };
document.getElementById('loadBtn').onclick = () => { loadGgFromDisk(); };

// Загружает GG из локального .txt файла (формат GraphGuidance::operator<<)
// и подменяет текущие weights/weightsOrig. Полезно когда текущий editor.html
// был сгенерирован раньше и веса в `.txt` уже изменились (например, прямой
// edit в другом редакторе или сохранение из другой сессии). Новый набор сразу
// показывается, undo/redo сбрасываются.
async function loadGgFromDisk() {
  let text;
  try {
    if (window.showOpenFilePicker) {
      const [handle] = await window.showOpenFilePicker({
        types: [{ description: 'GG dump (.txt)', accept: { 'text/plain': ['.txt'] } }],
      });
      const file = await handle.getFile();
      text = await file.text();
    } else {
      // Fallback: <input type=file>.
      text = await new Promise((resolve, reject) => {
        const inp = document.createElement('input');
        inp.type = 'file';
        inp.accept = '.txt';
        inp.onchange = () => {
          const f = inp.files && inp.files[0];
          if (!f) { reject(new Error('cancelled')); return; }
          const r = new FileReader();
          r.onload = () => resolve(String(r.result));
          r.onerror = () => reject(r.error || new Error('read failed'));
          r.readAsText(f);
        };
        inp.click();
      });
    }
  } catch (err) {
    if (err && (err.name === 'AbortError' || err.message === 'cancelled')) {
      setStatus('Load cancelled');
      return;
    }
    setStatus('Load failed: ' + (err && err.message || err), '#ef4444');
    return;
  }
  try {
    parseAndApplyGg(text);
    setStatus('Loaded .txt — weights replaced, undo/redo reset', '#4ade80');
  } catch (err) {
    setStatus('Parse failed: ' + (err && err.message || err), '#ef4444');
  }
}

// Парсит формат `MAP_TYPE...\\nGG\\n<rows> <cols>\\n<16 weight lines>` и
// подменяет `weights[d][a]` и `weightsOrig[d][a]`. Бросает Error при
// несовпадении размеров или количества токенов.
function parseAndApplyGg(text) {
  const lines = text.split(/\\r?\\n/);
  let i = lines.findIndex((l) => l === 'GG');
  if (i < 0) throw new Error("'GG' marker not found");
  i++;
  const header = (lines[i] || '').split(/\\s+/).filter(Boolean);
  if (header.length !== 2) throw new Error("malformed 'GG <rows> <cols>' header");
  const rs = parseInt(header[0]), cs = parseInt(header[1]);
  if (rs !== ROWS || cs !== COLS) {
    throw new Error(`size mismatch: file ${rs}x${cs} vs editor ${ROWS}x${COLS}`);
  }
  i++;
  const expected = ROWS * COLS;
  for (let d = 0; d < 4; d++) {
    for (let a = 0; a < 4; a++) {
      const tokens = (lines[i] || '').split(/\\s+/).filter(Boolean);
      if (tokens.length !== expected) {
        throw new Error(`dir=${d} action=${a}: expected ${expected} tokens, got ${tokens.length}`);
      }
      const arr = new Uint16Array(expected);
      for (let k = 0; k < expected; k++) {
        const t = tokens[k];
        if (t === 'x' || t === 'X') {
          arr[k] = BLOCK_VALUE;
        } else {
          let v = parseInt(t);
          if (!Number.isFinite(v)) v = 0;
          if (v < 0) v = 0;
          if (v > 65535) v = 65535;
          arr[k] = v;
        }
      }
      weights[d][a] = arr;
      weightsOrig[d][a] = new Uint16Array(arr);
      i++;
    }
  }
  // Опциональный PRIORITY-блок (слой agent priority). Нет блока → поле
  // сбрасывается к нейтральным единицам (файл — источник истины).
  const newPrio = new Float32Array(ROWS * COLS).fill(1);
  let pi = lines.findIndex((l) => l === 'PRIORITY');
  if (pi >= 0) {
    pi++;
    const ph = (lines[pi] || '').split(/\\s+/).filter(Boolean);
    if (ph.length !== 2 || parseInt(ph[0]) !== ROWS || parseInt(ph[1]) !== COLS) {
      throw new Error("malformed 'PRIORITY <rows> <cols>' header");
    }
    pi++;
    const vals = [];
    while (pi < lines.length && vals.length < expected) {
      const toks = lines[pi].split(/\\s+/).filter(Boolean);
      for (const t of toks) vals.push(parseFloat(t));
      pi++;
    }
    if (vals.length < expected) {
      throw new Error(`PRIORITY: expected ${expected} values, got ${vals.length}`);
    }
    for (let k = 0; k < expected; k++) {
      newPrio[k] = (Number.isFinite(vals[k]) && vals[k] >= 0) ? Math.fround(vals[k]) : 1;
    }
  }
  priority = newPrio;
  priorityOrig = new Float32Array(newPrio);
  // Опциональный COMPONENT-блок (слой components). Нет блока → слой
  // сбрасывается в -1 (файл — источник истины).
  const newComp = new Int32Array(ROWS * COLS).fill(-1);
  let ci = lines.findIndex((l) => l === 'COMPONENT');
  if (ci >= 0) {
    ci++;
    const ch = (lines[ci] || '').split(/\\s+/).filter(Boolean);
    if (ch.length !== 2 || parseInt(ch[0]) !== ROWS || parseInt(ch[1]) !== COLS) {
      throw new Error("malformed 'COMPONENT <rows> <cols>' header");
    }
    ci++;
    const vals = [];
    while (ci < lines.length && vals.length < expected) {
      const toks = lines[ci].split(/\\s+/).filter(Boolean);
      for (const t of toks) vals.push(parseInt(t));
      ci++;
    }
    if (vals.length < expected) {
      throw new Error(`COMPONENT: expected ${expected} values, got ${vals.length}`);
    }
    for (let k = 0; k < expected; k++) {
      newComp[k] = (Number.isFinite(vals[k]) && vals[k] >= 0) ? vals[k] : -1;
    }
  }
  component = newComp;
  componentOrig = new Int32Array(newComp);
  markCompDirty();
  undoStack.length = 0;
  redoStack.length = 0;
  // Если был активен distance — пересчёт на новых весах.
  recomputeDistanceIfActive();
  draw();
}

// Кэшируем handle файла после первого Save, чтобы Cmd-S писал тот же файл
// без диалога. forceDialog=true принудительно открывает picker (Save As).
let savedFileHandle = null;

async function save(forceDialog) {
  const lines = [];
  lines.push(`MAP_TYPE ${MAP_TYPE}`);
  lines.push(`MAP_NAME ${MAP_NAME}`);
  lines.push(`GUIDANCE_ENABLED ${GUIDANCE_ENABLED ? 1 : 0}`);
  lines.push(`ROWS ${ROWS}`);
  lines.push(`COLS ${COLS}`);
  lines.push('MAP_GRID');
  for (const row of MAP_GRID) lines.push(row);
  lines.push('GG');
  lines.push(`${ROWS} ${COLS}`);
  // Format like GraphGuidance::operator<< : 16 строк, по rows*cols значений.
  // Заблокированные клетки (BLOCK_VALUE) сериализуются как "x" — в C++
  // operator>> распознаёт этот sentinel и Graph::Graph не создаёт ребро.
  for (let d = 0; d < 4; d++) {
    for (let a = 0; a < 4; a++) {
      const w = weights[d][a];
      const parts = new Array(w.length);
      for (let i = 0; i < w.length; i++) {
        parts[i] = (w[i] === BLOCK_VALUE) ? 'x' : String(w[i]);
      }
      lines.push(parts.join(' '));
    }
  }
  // Слой "agent priority": PRIORITY-блок пишется только когда поле нарисовано
  // (хоть одно значение != 1) — файлы без поля остаются байт-в-байт прежними.
  // C++ (shared_env_bridge) читает блок под LORR_PRIORITY_FIELD=FILE|ENABLE.
  let prioDirty = false;
  for (let i = 0; i < priority.length; i++) {
    if (priority[i] !== 1) { prioDirty = true; break; }
  }
  if (prioDirty) {
    lines.push('PRIORITY');
    lines.push(`${ROWS} ${COLS}`);
    for (let x = 0; x < ROWS; x++) {
      const parts = new Array(COLS);
      for (let y = 0; y < COLS; y++) {
        parts[y] = fmtPrio(priority[x * COLS + y]);
      }
      lines.push(parts.join(' '));
    }
  }
  // Слой "components": COMPONENT-блок пишется только когда хоть одна клетка
  // назначена (id ≥ 0) — файлы без слоя остаются байт-в-байт прежними.
  // Формат: маркер COMPONENT, "rows cols", затем rows строк по cols int
  // (-1 = стена/не назначено). C++-читатели ищут блоки по маркер-строке,
  // поэтому дополнительный блок в хвосте им не мешает.
  let compAssigned = false;
  for (let i = 0; i < component.length; i++) {
    if (!wallMask[i] && component[i] >= 0) { compAssigned = true; break; }
  }
  if (compAssigned) {
    lines.push('COMPONENT');
    lines.push(`${ROWS} ${COLS}`);
    for (let x = 0; x < ROWS; x++) {
      const parts = new Array(COLS);
      for (let y = 0; y < COLS; y++) {
        const idx = x * COLS + y;
        parts[y] = wallMask[idx] ? '-1' : String(component[idx]);
      }
      lines.push(parts.join(' '));
    }
  }
  const text = lines.join('\\n') + '\\n';
  // Default name = stem of MAP_NAME без расширения (warehouse_long_corridor_large.map →
  // warehouse_long_corridor_large.txt). Это тот же путь, который bridge
  // авто-загружает из solution/guidance_graphs/<map>.txt — поэтому Save
  // сразу прямо там и кладёт.
  const cleanMap = MAP_NAME.replace(/\\.[^.]+$/, '');
  const suggestedName = `${cleanMap}.txt`;

  // Primary: File System Access API (Chrome/Edge/Opera). Поддерживает
  // повторную запись в тот же handle без диалога — пользователь один раз
  // выбирает solution/guidance_graphs/<map>.txt и потом Cmd-S
  // пишет туда молча. Bridge автоматически подхватывает.
  if (window.showSaveFilePicker) {
    try {
      let handle = (forceDialog ? null : savedFileHandle);
      if (!handle) {
        handle = await window.showSaveFilePicker({
          suggestedName,
          types: [{ description: 'GG dump (.txt)', accept: { 'text/plain': ['.txt'] } }],
        });
        savedFileHandle = handle;
      }
      const writable = await handle.createWritable();
      await writable.write(text);
      await writable.close();
      setStatus(`Saved → ${handle.name}. Use: LORR_LOAD_GG=<path> ./build/lifelong ...`);
      return;
    } catch (err) {
      if (err && err.name === 'AbortError') { setStatus('Save cancelled'); return; }
      console.warn('showSaveFilePicker failed, falling back to download:', err);
    }
  }

  // Fallback: download через <a download>. Файл попадёт в ~/Downloads,
  // оттуда руками положить в solution/guidance_graphs/.
  const blob = new Blob([text], { type: 'text/plain' });
  const url = URL.createObjectURL(blob);
  const link = document.createElement('a');
  link.href = url;
  link.download = suggestedName;
  link.click();
  URL.revokeObjectURL(url);
  setStatus(
    `Downloaded ${link.download}. Move to solution/guidance_graphs/ then: ` +
    `LORR_LOAD_GG=solution/guidance_graphs/${link.download} ./build/lifelong ...`
  );
}

function resetView() {
  resize();
  cellSize = Math.max(2, Math.min(40,
    Math.floor(Math.min(cv.width, cv.height) / Math.max(ROWS, COLS))));
  viewX = (cv.width  - COLS * cellSize) / 2;
  viewY = (cv.height - ROWS * cellSize) / 2;
  draw();
}

window.addEventListener('error', (e) => {
  info.textContent = 'GLOBAL ERROR: ' + (e.message || e.error);
  console.error(e);
});
(async () => {
  try {
    info.textContent = 'decoding 16 pairs (' + ENCODING + ')…';
    for (let d = 0; d < 4; d++) {
      for (let a = 0; a < 4; a++) {
        const w = (ENCODING === 'raw')
          ? decodeB64Uint16(WEIGHTS_DATA[d][a])
          : await decodePngB64ToUint16(WEIGHTS_DATA[d][a]);
        weights[d][a] = new Uint16Array(w);
        weightsOrig[d][a] = new Uint16Array(w);
        info.textContent = 'decoding ' + (d * 4 + a + 1) + '/16…';
      }
    }
    wallMask = decodeBase64ToUint8(WALLS_B64);
    priority = new Float32Array(ROWS * COLS).fill(1);
    if (Array.isArray(PRIORITY_INIT) && PRIORITY_INIT.length === ROWS * COLS) {
      for (let i = 0; i < priority.length; i++) {
        const v = PRIORITY_INIT[i];
        priority[i] = (Number.isFinite(v) && v >= 0) ? Math.fround(v) : 1;
      }
    }
    priorityOrig = new Float32Array(priority);
    component = new Int32Array(ROWS * COLS).fill(-1);
    if (Array.isArray(COMPONENT_INIT) && COMPONENT_INIT.length === ROWS * COLS) {
      for (let i = 0; i < component.length; i++) {
        const v = COMPONENT_INIT[i];
        component[i] = (Number.isFinite(v) && v >= 0) ? (v | 0) : -1;
      }
    }
    componentOrig = new Int32Array(component);
    syncBrushDisabled();
    resize();
    resetView();
    setStatus('Ready. Drag to draw, Cmd/Ctrl-S to save.');
  } catch (err) {
    info.textContent = 'ERROR: ' + (err && err.message || err);
    setStatus('LOAD FAILED — see info bar', '#ef4444');
    console.error(err);
  }
})();
</script>
</body>
</html>
"""

    # Грид как массив строк для JS — каждая строка отдельным элементом, чтобы
    # не делать много escape-операций при сохранении.
    map_grid_json = json.dumps(dump.grid)
    html = (html
        .replace("__TITLE__", title_text)
        .replace("__GUIDANCE_ENABLED__", "true" if dump.guidance_enabled else "false")
        .replace("__ROWS__", str(dump.rows))
        .replace("__COLS__", str(dump.cols))
        .replace("__WEIGHTS_B64__", json.dumps(weights_data))
        .replace("__WALLS_B64__", json.dumps(walls_b64))
        .replace("__ENCODING__", json.dumps(encoding))
        .replace("__MAP_TYPE_JSON__", json.dumps(dump.map_type))
        .replace("__MAP_NAME_JSON__", json.dumps(dump.map_name))
        .replace("__MAP_GRID_JSON__", map_grid_json)
        .replace("__PRIORITY_JSON__", json.dumps(priority_values))
        .replace("__COMPONENT_JSON__", json.dumps(component_values)))
    out_path.write_text(html, encoding="utf-8")


def render_summary_grid(dump: GGDump, out_path: Path) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError as e:
        sys.stderr.write(f"matplotlib/numpy not available, skipping summary: {e}\n")
        return

    rows, cols = dump.rows, dump.cols
    aspect = cols / max(rows, 1)
    cell_w = min(5.0, max(2.5, aspect * 3.0))
    cell_h = min(5.0, max(2.5, cell_w / max(aspect, 0.01)))
    fig, axes = plt.subplots(
        NUM_ACTIONS,
        NUM_DIRS,
        figsize=(cell_w * NUM_DIRS, cell_h * NUM_ACTIONS),
        dpi=160,
    )
    cmap = plt.get_cmap("RdYlGn_r")
    cmap.set_bad(color="black")
    wall_mask = np.array(
        [[dump.grid[x][y] == "@" for y in range(cols)] for x in range(rows)]
    )
    for a in range(NUM_ACTIONS):
        for d in range(NUM_DIRS):
            ax = axes[a, d]
            plane = np.array(dump.weights[d][a], dtype=float).reshape(rows, cols)
            plane_masked = np.ma.masked_where(wall_mask, plane)
            im = ax.imshow(plane_masked, cmap=cmap, interpolation="nearest")
            ax.set_title(f"dir={DIR_GLYPHS[d]} action={ACTION_GLYPHS[a]}", fontsize=9)
            ax.set_xticks([])
            ax.set_yticks([])
            fig.colorbar(im, ax=ax, fraction=0.046, pad=0.02)
    fig.suptitle(
        f"{dump.map_name} ({dump.map_type}, {rows}x{cols}) — все 16 пар (dir × action)",
        fontsize=12,
    )
    fig.tight_layout(rect=[0, 0, 1, 0.97])
    fig.savefig(out_path, dpi=160, bbox_inches="tight")
    plt.close(fig)


# ---------------------------------------------------------------------------
# Pipeline для одной карты.
# ---------------------------------------------------------------------------


def visualize_dump(dump: GGDump, out_dir: Path, args: argparse.Namespace) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    total_cells = dump.rows * dump.cols
    auto_no_numbers = args.no_numbers or (total_cells > 8000)
    if auto_no_numbers and not args.no_numbers and total_cells > 8000:
        print(f"[gg-viz]   карта большая ({dump.rows}x{dump.cols}); SVG-цифры выключены")
    use_embedded_png = total_cells > args.svg_max_cells
    if use_embedded_png and not args.no_svg:
        print(
            f"[gg-viz]   карта огромная ({total_cells} клеток > {args.svg_max_cells}); "
            f"SVG будет embedded-PNG (image-rendering: pixelated — идеальный zoom без блюра)"
        )

    for d in range(NUM_DIRS):
        for a in range(NUM_ACTIONS):
            base = f"dir{d}_{DIR_LABELS[d]}__action{a}_{ACTION_LABELS[a]}"
            if not args.no_svg:
                svg_path = out_dir / f"{base}.svg"
                if use_embedded_png:
                    render_svg_with_embedded_png(
                        dump, d, a, svg_path, cell_size=args.cell_size,
                    )
                else:
                    render_svg(
                        dump, d, a, svg_path,
                        cell_size=args.cell_size,
                        show_numbers=not auto_no_numbers,
                    )
            if not args.no_heatmap:
                render_heatmap(dump, d, a, out_dir / f"{base}_heatmap.png")

    if not args.no_summary and not args.no_heatmap:
        render_summary_grid(dump, out_dir / "summary_grid.png")

    if not args.no_viewer:
        viewer_path = out_dir / "viewer.html"
        render_html_viewer(dump, viewer_path)
        print(f"[gg-viz]   viewer (pan/zoom + numbers): {viewer_path}")

    if not args.no_editor:
        editor_path = out_dir / "editor.html"
        render_html_editor(dump, editor_path)
        print(f"[gg-viz]   editor (click/drag-to-fill + Save):  {editor_path}")


# ---------------------------------------------------------------------------
# CLI.
# ---------------------------------------------------------------------------


def make_argparser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument(
        "maps",
        nargs="*",
        help=(
            "Имена карт (alias из SERVER_MAPS): "
            + ", ".join(sorted(SERVER_MAPS.keys()))
        ),
    )
    p.add_argument("--all", action="store_true", help="Прогнать все 11 серверных карт")
    p.add_argument(
        "--list",
        action="store_true",
        help="Напечатать какие карты запустит --all и выйти, не собирая ничего.",
    )
    p.add_argument(
        "--dry-run",
        action="store_true",
        help="Показать план (карты + пути), но не собирать и не запускать.",
    )
    p.add_argument(
        "--from-dump",
        type=Path,
        action="append",
        default=[],
        help="Использовать готовый дамп (можно повторять). Пропускает сборку и lifelong.",
    )
    p.add_argument(
        "--json",
        type=Path,
        action="append",
        default=[],
        help="Произвольный input.json (можно повторять). Out-dir будет по basename'у.",
    )
    p.add_argument(
        "--out-dir",
        type=Path,
        default=None,
        help="Корень для вывода (default: <repo>/gg_viz). Внутри будут <map>/.",
    )
    p.add_argument("--no-build", action="store_true", help="Не собирать lifelong")
    p.add_argument("--rebuild", action="store_true", help="Снести build/ и собрать заново")
    p.add_argument(
        "-j", "--jobs",
        type=int,
        default=max(1, (os.cpu_count() or 4)),
        help="Сколько потоков для cmake --build",
    )
    p.add_argument("--cell-size", type=int, default=24, help="SVG cell size px (default 24)")
    p.add_argument("--no-svg", action="store_true")
    p.add_argument("--no-heatmap", action="store_true")
    p.add_argument("--no-numbers", action="store_true")
    p.add_argument("--no-summary", action="store_true")
    p.add_argument("--no-viewer", action="store_true", help="Не генерировать viewer.html")
    p.add_argument("--no-editor", action="store_true", help="Не генерировать editor.html")
    p.add_argument(
        "--svg-max-cells",
        type=int,
        default=100_000,
        help="Если карта больше — SVG → pixel-PNG (default 100000)",
    )
    p.add_argument("--pixel-upscale", type=int, default=1)
    p.add_argument(
        "--keep-dumps",
        action="store_true",
        help="Не удалять txt-дампы после визуализации (default: дампы остаются в out-dir/_dumps/)",
    )
    p.add_argument(
        "--no-stored",
        action="store_true",
        help=("По умолчанию если есть solution/guidance_graphs/<map>.txt — "
              "редактор стартует с этих весов и Save кладёт туда же. "
              "Этот флаг отключает auto-pickup → запускается lifelong с "
              "LORR_DUMP_GG (программные set_*() веса)."),
    )
    return p


def stored_gg_path_for_input_json(repo: Path, json_path: Path) -> Path | None:
    """Возвращает путь к solution/guidance_graphs/<map>.txt по input.json,
    если файл существует. Иначе None.

    Map basename без расширения берётся из json'а (поле "mapFile" → basename).
    Та же логика что в bridge::ensure_backend (auto-load).
    """
    try:
        cfg = json.loads(json_path.read_text())
    except Exception:
        return None
    map_rel = cfg.get("mapFile")
    if not map_rel:
        return None
    stem = Path(map_rel).stem
    candidate = repo / "solution" / "guidance_graphs" / f"{stem}.txt"
    return candidate if candidate.exists() else None


def resolve_targets(args: argparse.Namespace, repo: Path) -> list[tuple[str, Path | None, Path | None]]:
    """Возвращает список (label, input_json_or_None, dump_path_or_None)."""
    import json as _json_mod  # noqa: F401  (json уже импортирован, дублируем чтобы не тащить наверх)
    targets: list[tuple[str, Path | None, Path | None]] = []

    def maybe_pick_stored(label: str, input_json: Path) -> tuple[str, Path | None, Path | None]:
        """Если есть solution/guidance_graphs/<map>.txt, рендерим из него
        вместо запуска lifelong. Это значит editor.html сразу содержит
        актуальные веса из stored-файла, и Save кладёт их туда же.
        """
        if args.no_stored:
            return (label, input_json, None)
        stored = stored_gg_path_for_input_json(repo, input_json)
        if stored is not None:
            try:
                rel = stored.relative_to(repo)
                print(f"[gg-viz]   {label}: using stored GG → {rel}")
            except ValueError:
                print(f"[gg-viz]   {label}: using stored GG → {stored}")
            return (label, None, stored)
        return (label, input_json, None)

    if args.all:
        for name, rel in SERVER_MAPS.items():
            targets.append(maybe_pick_stored(name, repo / rel))

    for name in args.maps:
        if name not in SERVER_MAPS:
            sys.stderr.write(
                f"[gg-viz] unknown map alias: {name!r}. Known: "
                f"{', '.join(sorted(SERVER_MAPS.keys()))}\n"
            )
            sys.exit(2)
        targets.append(maybe_pick_stored(name, repo / SERVER_MAPS[name]))

    for json_path in args.json:
        json_abs = json_path if json_path.is_absolute() else (Path.cwd() / json_path).resolve()
        if not json_abs.exists():
            sys.stderr.write(f"[gg-viz] json not found: {json_abs}\n")
            sys.exit(2)
        label = json_abs.stem
        targets.append(maybe_pick_stored(label, json_abs))

    for dump_path in args.from_dump:
        dump_abs = dump_path if dump_path.is_absolute() else (Path.cwd() / dump_path).resolve()
        if not dump_abs.exists():
            sys.stderr.write(f"[gg-viz] dump not found: {dump_abs}\n")
            sys.exit(2)
        label = dump_abs.stem.replace("_gg", "")
        targets.append((label, None, dump_abs))

    if not targets:
        sys.stderr.write(
            "[gg-viz] не указано ни одной карты. Примеры:\n"
            "  python3 scripts/visualize_gg.py maze-A\n"
            "  python3 scripts/visualize_gg.py --all\n"
            "  python3 scripts/visualize_gg.py --from-dump /tmp/gg.txt\n"
            "Список карт: " + ", ".join(sorted(SERVER_MAPS.keys())) + "\n"
        )
        sys.exit(2)
    return targets


def print_plan(targets: list[tuple[str, Path | None, Path | None]], out_root: Path) -> None:
    print(f"[gg-viz] план: {len(targets)} цел(и/ей), вывод → {out_root}")
    label_w = max((len(label) for label, _, _ in targets), default=8)
    for i, (label, input_json, dump_path) in enumerate(targets, 1):
        if dump_path is not None:
            src = f"from-dump: {dump_path}"
        elif input_json is not None:
            try:
                rel = input_json.relative_to(repo_root())
            except ValueError:
                rel = input_json
            src = f"input:     {rel}"
        else:
            src = "(no source)"
        print(f"[gg-viz]   {i:2d}. {label:<{label_w}}  →  {src}")


def main() -> int:
    args = make_argparser().parse_args()
    repo = repo_root()
    build_dir = repo / "build"
    lifelong_bin = build_dir / "lifelong"
    out_root = args.out_dir or (repo / "gg_viz")

    if args.list:
        print("Список карт, которые запустит --all (те же alias'ы для отдельного запуска):\n")
        label_w = max(len(k) for k in SERVER_MAPS.keys())
        for name, rel in SERVER_MAPS.items():
            print(f"  {name:<{label_w}}  →  {rel}")
        print(f"\nВсего: {len(SERVER_MAPS)} карт. Запуск всех: python3 scripts/visualize_gg.py --all")
        return 0

    out_root.mkdir(parents=True, exist_ok=True)
    dumps_dir = out_root / "_dumps"
    dumps_dir.mkdir(parents=True, exist_ok=True)

    targets = resolve_targets(args, repo)
    needs_run = any(dump is None for _, _, dump in targets)

    print_plan(targets, out_root)
    if args.dry_run:
        print("[gg-viz] --dry-run: ничего не запускаю.")
        return 0

    if needs_run and not args.no_build:
        configure_and_build(repo, build_dir, args.jobs, args.rebuild)
    failures: list[str] = []
    for label, input_json, dump_path in targets:
        try:
            print(f"\n[gg-viz] === {label} ===")
            if dump_path is None:
                dump_path = dumps_dir / f"{label}_gg.txt"
                run_dump(repo, lifelong_bin, input_json, dump_path)
            print(f"[gg-viz]   parsing {dump_path}")
            dump = parse_dump(dump_path)
            print(
                f"[gg-viz]   {dump.map_name} ({dump.map_type}, "
                f"{dump.rows}x{dump.cols}, guidance_enabled={dump.guidance_enabled})"
            )
            out_dir = out_root / label
            visualize_dump(dump, out_dir, args)
            print(f"[gg-viz]   wrote → {out_dir}/")
            if not args.keep_dumps and (input_json is not None):
                # Дамп был сгенерирован нами; оставляем в _dumps/, чтобы можно
                # было дёшево перерендерить через --from-dump.
                pass
        except Exception as e:
            sys.stderr.write(f"[gg-viz]   FAILED on {label}: {e}\n")
            failures.append(label)

    print(f"\n[gg-viz] DONE. {len(targets) - len(failures)}/{len(targets)} ok")
    print(f"[gg-viz] outputs in {out_root}/")
    if failures:
        print(f"[gg-viz] failures: {', '.join(failures)}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
