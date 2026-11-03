#!/usr/bin/env python3
"""Structured analysis traffic-heatmap'ов и GG dumps — для AI agent.

AI agent может "видеть" heatmap несколькими способами:

  1. **Read .txt напрямую** — ASCII-палитра ('█▓▒x+·' горячее → холодное).
     Самый дешёвый: `Read(logs/heatmap_orz_00_*-wait.txt)` сразу даёт
     визуальное представление.

  2. **Read .png** — после `python3 scripts/visualize_heatmap.py ...`
     генерируется PNG, который Read tool отображает как изображение
     (multimodal). Полезно когда нужна визуальная проверка цветовой
     шкалы.

  3. **Structured analysis (этот скрипт)** — выдаёт top-N hot cells,
     histogram, обнаружение узких мест (1-cell-wide коридоры) и
     mismatch'и между heatmap и GG. Когда AI нужны числа, а не картинка.

Примеры использования:

  # top-20 hottest cells в одном файле
  python3 scripts/inspect_heatmap.py logs/heatmap_orz_*-wait.txt

  # top-20 hottest cells из свежего benchmark out_*.json["heatmap"]["wait"]
  python3 scripts/inspect_heatmap.py logs/out/out_*rand-A*ENABLE*.json --heatmap-kind wait

  # сравнить два прогона (baseline vs after-tweak): какие cells остыли,
  # какие новые горячие
  python3 scripts/inspect_heatmap.py --diff baseline.txt tweaked.txt

  # обнаружение узких коридоров в карте (без heatmap)
  python3 scripts/inspect_heatmap.py --bottlenecks example_problems/game.domain/orz.json

  # mismatch detection: hot cells в heatmap но baseline GG-вес → undershot
  python3 scripts/inspect_heatmap.py --gg /tmp/orz_gg_dump.txt \\
      --heatmap logs/heatmap_orz_*-wait.txt

  # JSON-output для дальнейшей обработки
  python3 scripts/inspect_heatmap.py logs/heatmap_*-wait.txt --json
"""
from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from pathlib import Path
from typing import Optional

DEFAULT_PALETTE = " ·+x▒▓█"
WALL_CHAR = "@"


# ---------------- heatmap parsing ----------------

def parse_heatmap_txt(path: Path, palette: str = DEFAULT_PALETTE) -> tuple[list[list[int]], list[list[bool]]]:
    """Возвращает (bucket_grid, wall_grid). bucket_grid[r][c] ∈ [0, len(palette)-1].

    Walls помечены как True в wall_grid; в bucket_grid у них 0.
    """
    text = Path(path).read_text(encoding="utf-8")
    lines = text.splitlines()
    if not lines:
        raise ValueError(f"{path}: empty")
    header = lines[0].split()
    rows = int(header[0])
    cols = int(header[1])
    char_to_bucket = {ch: i for i, ch in enumerate(palette)}
    bucket: list[list[int]] = [[0] * cols for _ in range(rows)]
    walls: list[list[bool]] = [[False] * cols for _ in range(rows)]
    for r in range(rows):
        line = lines[1 + r] if r + 1 < len(lines) else ""
        for c in range(cols):
            ch = line[c] if c < len(line) else palette[0]
            if ch == WALL_CHAR:
                walls[r][c] = True
                continue
            bucket[r][c] = char_to_bucket.get(ch, 0)
    return bucket, walls


def _bucketize_numeric_grid(grid: list[list[int]], walls: list[list[bool]],
                            palette: str = DEFAULT_PALETTE) -> list[list[int]]:
    """Convert raw heatmap counts to the same small bucket scale as .txt maps.

    Bucket 0 means no traffic. Positive cells are split by percentiles into
    buckets 1..len(palette)-1, keeping output stable enough for quick GG work.
    """
    rows = len(grid)
    cols = len(grid[0]) if rows else 0
    max_level = max(0, len(palette) - 1)
    bucket: list[list[int]] = [[0] * cols for _ in range(rows)]
    positives = sorted(
        int(grid[r][c])
        for r in range(rows)
        for c in range(cols)
        if not walls[r][c] and int(grid[r][c]) > 0
    )
    if not positives or max_level == 0:
        return bucket

    cutoffs: list[int] = []
    # Five cutoffs for the default seven-level palette: p5/p20/p50/p80/p95.
    # For custom palettes, spread cutoffs evenly through the positive sample.
    if max_level == 6:
        percentiles = [5, 20, 50, 80, 95]
    else:
        percentiles = [int(round(100.0 * i / max_level)) for i in range(1, max_level)]
    last_idx = len(positives) - 1
    for p in percentiles:
        idx = min(last_idx, max(0, int(round(last_idx * p / 100.0))))
        cutoffs.append(positives[idx])

    for r in range(rows):
        for c in range(cols):
            if walls[r][c]:
                continue
            value = int(grid[r][c])
            if value <= 0:
                continue
            level = 1
            while level < max_level and value > cutoffs[level - 1]:
                level += 1
            bucket[r][c] = level
    return bucket


def parse_heatmap_json(path: Path, heatmap_kind: str = "wait",
                       palette: str = DEFAULT_PALETTE) -> tuple[list[list[int]], list[list[bool]]]:
    """Parse benchmark out_*.json with an embedded ``heatmap`` field."""
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or not isinstance(data.get("heatmap"), dict):
        raise ValueError(f"{path}: missing out_json['heatmap']")
    hm = data["heatmap"]
    rows = int(hm.get("rows", 0) or 0)
    cols = int(hm.get("cols", 0) or 0)
    if rows <= 0 or cols <= 0:
        raise ValueError(f"{path}: invalid heatmap dimensions")
    raw_grid = hm.get(heatmap_kind)
    if not isinstance(raw_grid, list) or len(raw_grid) != rows:
        raise ValueError(f"{path}: missing heatmap kind {heatmap_kind!r}")

    walls_raw = hm.get("walls")
    walls: list[list[bool]] = [[False] * cols for _ in range(rows)]
    if isinstance(walls_raw, list) and len(walls_raw) == rows:
        for r in range(rows):
            row = walls_raw[r]
            if not isinstance(row, list):
                continue
            for c in range(min(cols, len(row))):
                walls[r][c] = bool(row[c])

    grid: list[list[int]] = [[0] * cols for _ in range(rows)]
    for r in range(rows):
        row = raw_grid[r]
        if not isinstance(row, list):
            raise ValueError(f"{path}: heatmap row {r} is not a list")
        for c in range(min(cols, len(row))):
            grid[r][c] = int(row[c])
    return _bucketize_numeric_grid(grid, walls, palette), walls


def parse_heatmap(path: Path, palette: str = DEFAULT_PALETTE,
                  heatmap_kind: str = "wait") -> tuple[list[list[int]], list[list[bool]]]:
    """Parse legacy ASCII heatmap .txt or benchmark out_*.json heatmap."""
    if path.suffix == ".json":
        return parse_heatmap_json(path, heatmap_kind=heatmap_kind, palette=palette)
    return parse_heatmap_txt(path, palette)


# ---------------- analyses ----------------

def top_hot_cells(bucket: list[list[int]], walls: list[list[bool]], n: int = 20) -> list[tuple[int, int, int]]:
    """Возвращает [(bucket_value, row, col)] сортировано по убыванию."""
    rows = len(bucket)
    cols = len(bucket[0]) if rows else 0
    flat = []
    for r in range(rows):
        for c in range(cols):
            if walls[r][c]:
                continue
            v = bucket[r][c]
            if v > 0:
                flat.append((v, r, c))
    flat.sort(reverse=True)
    return flat[:n]


def bucket_histogram(bucket: list[list[int]], walls: list[list[bool]], palette: str = DEFAULT_PALETTE) -> dict:
    """Распределение клеток по bucket-уровням."""
    rows = len(bucket)
    cols = len(bucket[0]) if rows else 0
    counts: Counter[int] = Counter()
    total_free = 0
    total_walls = 0
    for r in range(rows):
        for c in range(cols):
            if walls[r][c]:
                total_walls += 1
            else:
                counts[bucket[r][c]] += 1
                total_free += 1
    histogram = []
    for level in range(len(palette)):
        cnt = counts.get(level, 0)
        pct = (cnt / total_free * 100.0) if total_free else 0.0
        histogram.append({
            "level": level,
            "char": palette[level],
            "label": ["cold", "very-low", "low", "med-low", "med-high", "high", "hot"][level]
                     if level < 7 else f"level{level}",
            "cells": cnt,
            "pct_of_free": round(pct, 2),
        })
    return {
        "total_cells": rows * cols,
        "free_cells": total_free,
        "wall_cells": total_walls,
        "histogram": histogram,
    }


def detect_bottlenecks(walls: list[list[bool]], min_corridor_len: int = 3) -> list[dict]:
    """Простое детектирование 1-cell-wide коридоров: free cell с ровно 2
    проходимыми соседями по 4-направлениям, причём соседи на одной оси
    (строго через клетку = коридор, не junction).

    Возвращает список dict'ов — каждый коридор как (row, col, axis).
    """
    rows = len(walls)
    cols = len(walls[0]) if rows else 0
    corridor_cells = []
    for r in range(rows):
        for c in range(cols):
            if walls[r][c]:
                continue
            n_open = 0
            opens = []
            for dr, dc, axis in [(-1, 0, "v"), (1, 0, "v"), (0, -1, "h"), (0, 1, "h")]:
                nr, nc = r + dr, c + dc
                if 0 <= nr < rows and 0 <= nc < cols and not walls[nr][nc]:
                    n_open += 1
                    opens.append(axis)
            if n_open == 2 and len(set(opens)) == 1:
                corridor_cells.append({"row": r, "col": c, "axis": opens[0]})
    return corridor_cells


def diff_heatmaps(b1: list[list[int]], b2: list[list[int]],
                  walls: list[list[bool]], top_n: int = 10) -> dict:
    """Сравнение двух heatmap'ов (одинакового размера).

    Возвращает:
      - cooled: cells где b2 < b1 (больше всего охладилось)
      - heated: cells где b2 > b1 (больше всего нагрелось)
    """
    rows = len(b1)
    cols = len(b1[0]) if rows else 0
    deltas = []
    for r in range(rows):
        for c in range(cols):
            if walls[r][c]:
                continue
            d = b2[r][c] - b1[r][c]
            if d != 0:
                deltas.append((d, r, c, b1[r][c], b2[r][c]))
    deltas.sort()
    cooled = [{"delta": d[0], "row": d[1], "col": d[2], "before": d[3], "after": d[4]}
              for d in deltas[:top_n]]
    deltas.sort(reverse=True)
    heated = [{"delta": d[0], "row": d[1], "col": d[2], "before": d[3], "after": d[4]}
              for d in deltas[:top_n]]
    return {"cooled": cooled, "heated": heated}


# ---------------- output formatters ----------------

def render_text_summary(report: dict, palette: str = DEFAULT_PALETTE) -> str:
    out: list[str] = []
    out.append(f"=== {report.get('source', '<unknown>')} ===")
    if "shape" in report:
        out.append(f"shape: {report['shape']['rows']}x{report['shape']['cols']} "
                   f"(free={report['shape']['free']}, walls={report['shape']['walls']})")
    if "histogram" in report:
        out.append("\nBucket distribution (% of free cells):")
        for entry in report["histogram"]:
            bar = "█" * int(entry["pct_of_free"] / 2)
            out.append(f"  [{entry['level']}] {entry['char']!r} {entry['label']:>10s}: "
                       f"{entry['cells']:>6d}  {entry['pct_of_free']:>5.1f}%  {bar}")
    if "top_hot" in report:
        out.append(f"\nTop-{len(report['top_hot'])} hottest cells:")
        for v, r, c in report["top_hot"]:
            out.append(f"  bucket={v} ({palette[v]!r}) @ (r={r}, c={c})")
    if "bottlenecks_count" in report:
        out.append(f"\n1-cell corridors: {report['bottlenecks_count']} cells "
                   f"({report.get('bottlenecks_pct', 0):.1f}% of free)")
    if "diff" in report:
        out.append("\nDelta vs baseline:")
        if report["diff"]["cooled"]:
            out.append("  cooled (top 10):")
            for d in report["diff"]["cooled"]:
                out.append(f"    Δ={d['delta']:+d}  (r={d['row']}, c={d['col']})  "
                           f"{d['before']}→{d['after']}")
        if report["diff"]["heated"]:
            out.append("  heated (top 10):")
            for d in report["diff"]["heated"]:
                out.append(f"    Δ={d['delta']:+d}  (r={d['row']}, c={d['col']})  "
                           f"{d['before']}→{d['after']}")
    if "mismatch" in report:
        mm = report["mismatch"]
        out.append("")
        out.append("Mismatch GG vs heatmap:")
        if mm.get("note"):
            out.append(f"  note: {mm['note']}")
        under = mm.get("undershot", [])
        over = mm.get("overshot", [])
        out.append(f"  undershot (hot in heatmap, FW-вес ≤ 1): {len(under)}")
        for u in under:
            out.append(f"    bucket={u['bucket']}  fw_max={u['fw_weight_max']}  "
                       f"@ (r={u['row']}, c={u['col']})")
        out.append(f"  overshot (FW-вес ≥ 10, но bucket=0): {len(over)}")
        for o in over:
            out.append(f"    bucket={o['bucket']}  fw_max={o['fw_weight_max']}  "
                       f"@ (r={o['row']}, c={o['col']})")
    if "bottlenecks_sample" in report:
        out.append("")
        out.append("Bottleneck sample (1-cell corridors):")
        for b in report["bottlenecks_sample"]:
            out.append(f"    axis={b['axis']}  @ (r={b['row']}, c={b['col']})")
    return "\n".join(out)


# ---------------- mismatch GG vs heatmap ----------------

def parse_gg_dump(path: Path) -> Optional[dict]:
    """Парсит файл, дампленный через LORR_DUMP_GG. Возвращает {rows, cols,
    map_grid: list[str], gg_planes: list[list[list[int]]]} (16 planes).

    Формат после маркера ``GG\\n``: одна строка ``rows cols`` + 16 строк
    (одна на пару dir × action), каждая содержит ``rows*cols`` чисел.
    См. ``GraphGuidance::operator<<`` в
    ``solution/src/environment/graph_guidance.cpp``.

    Возвращает None если формат не распознан.
    """
    text = Path(path).read_text(encoding="utf-8")
    lines = text.splitlines()
    if not lines:
        return None
    rows: Optional[int] = None
    cols: Optional[int] = None
    i = 0
    map_grid: list[str] = []
    gg_planes: list[list[list[int]]] = []
    while i < len(lines):
        line = lines[i].strip()
        if line.startswith("ROWS "):
            rows = int(line.split()[1])
        elif line.startswith("COLS "):
            cols = int(line.split()[1])
        elif line == "MAP_GRID" and rows is not None:
            for r in range(rows):
                i += 1
                map_grid.append(lines[i] if i < len(lines) else "")
        elif line == "GG":
            # next: rows cols header (duplicate)
            i += 1
            if i < len(lines):
                hdr = lines[i].split()
                if len(hdr) == 2:
                    rows = int(hdr[0])
                    cols = int(hdr[1])
            # 16 plain text lines (4 dir × 4 action), each containing rows*cols
            # numbers separated by spaces. We reshape each line into rows × cols.
            n_cells = (rows or 0) * (cols or 0)
            for _plane_idx in range(16):
                i += 1
                if i >= len(lines) or n_cells == 0 or (cols or 0) == 0:
                    gg_planes.append([])
                    continue
                tokens = lines[i].split()
                if len(tokens) < n_cells:
                    tokens = tokens + ["0"] * (n_cells - len(tokens))
                nums = [
                    2 ** 32 - 1 if t in ("x", "X") else int(t)
                    for t in tokens[:n_cells]
                ]
                # split flat row-major (rows × cols) — same order as serializer.
                plane: list[list[int]] = [
                    nums[r * (cols or 0):(r + 1) * (cols or 0)]
                    for r in range(rows or 0)
                ]
                gg_planes.append(plane)
            break
        i += 1
    if rows is None or cols is None:
        return None
    return {"rows": rows, "cols": cols, "map_grid": map_grid, "gg_planes": gg_planes}


def mismatch_gg_vs_heatmap(gg: dict, bucket: list[list[int]], walls: list[list[bool]],
                           top_n: int = 10) -> dict:
    """Mismatch detection: cells где heatmap-bucket высокий (≥4 из 6),
    но FW-вес в GG = baseline (1) во всех 4 направлениях. Это «hot cell без
    штрафа» — кандидат на повышение веса в `set_*()`.

    Также обратное: cells с высоким FW-весом в GG (>10), но bucket=0
    (не используется).
    """
    rows = len(bucket)
    cols = len(bucket[0]) if rows else 0
    if not gg["gg_planes"] or len(gg["gg_planes"]) < 4:
        return {"undershot": [], "overshot": [], "note": "GG planes not parsed"}

    # GG planes layout: dir 0..3, action 0..3 (FW=0). FW weights = planes 0, 4, 8, 12.
    fw_planes = [gg["gg_planes"][d * 4] for d in range(4) if d * 4 < len(gg["gg_planes"])]

    undershot = []  # hot in heatmap, no FW-penalty in GG
    overshot = []   # high FW-penalty in GG, but cold in heatmap
    for r in range(rows):
        for c in range(cols):
            if walls[r][c]:
                continue
            b = bucket[r][c]
            fw_max = max((p[r][c] for p in fw_planes if r < len(p) and c < len(p[r])), default=1)
            if b >= 4 and fw_max <= 1:
                undershot.append({"row": r, "col": c, "bucket": b, "fw_weight_max": fw_max})
            if fw_max >= 10 and b == 0:
                overshot.append({"row": r, "col": c, "bucket": b, "fw_weight_max": fw_max})
    undershot.sort(key=lambda x: (-x["bucket"], x["row"], x["col"]))
    overshot.sort(key=lambda x: (-x["fw_weight_max"], x["row"], x["col"]))
    return {"undershot": undershot[:top_n], "overshot": overshot[:top_n]}


# ---------------- main ----------------

def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("inputs", nargs="*", type=Path,
                    help="heatmap .txt файлы (top-K анализ)")
    ap.add_argument("--diff", nargs=2, type=Path, metavar=("BEFORE", "AFTER"),
                    help="diff между двумя heatmap'ами (одинаковая форма)")
    ap.add_argument("--bottlenecks", type=Path, metavar="MAP",
                    help="детект 1-cell коридоров на карте (.json или heatmap.txt)")
    ap.add_argument("--gg", type=Path, metavar="GG_DUMP",
                    help="GG dump файл (от LORR_DUMP_GG=...)")
    ap.add_argument("--heatmap", type=Path, metavar="HEATMAP",
                    help="heatmap для mismatch анализа (использовать с --gg)")
    ap.add_argument("--heatmap-kind", choices=("wait", "visit", "forward", "rotate"),
                    default="wait",
                    help="какой out_json['heatmap'] grid читать из .json (default: wait)")
    ap.add_argument("--top", type=int, default=20,
                    help="сколько top-K cells показать (default: 20)")
    ap.add_argument("--palette", type=str, default=DEFAULT_PALETTE,
                    help=f"символы палитры (default: {DEFAULT_PALETTE!r})")
    ap.add_argument("--json", action="store_true",
                    help="вывод в JSON (для дальнейшей обработки)")
    args = ap.parse_args()

    reports: list[dict] = []

    if args.diff:
        before, after = args.diff
        b1, walls = parse_heatmap(before, args.palette, args.heatmap_kind)
        b2, _ = parse_heatmap(after, args.palette, args.heatmap_kind)
        if len(b1) != len(b2) or (b1 and len(b1[0]) != len(b2[0])):
            print(f"shape mismatch: {before} vs {after}", file=sys.stderr)
            return 2
        diff = diff_heatmaps(b1, b2, walls, top_n=args.top)
        reports.append({
            "source": f"diff({before.name} → {after.name})",
            "shape": {"rows": len(b1), "cols": len(b1[0]) if b1 else 0,
                      "free": sum(1 for r in walls for w in r if not w),
                      "walls": sum(1 for r in walls for w in r if w)},
            "diff": diff,
        })

    if args.gg and args.heatmap:
        bucket, walls = parse_heatmap(args.heatmap, args.palette, args.heatmap_kind)
        gg = parse_gg_dump(args.gg)
        if gg is None:
            print(f"failed to parse GG dump: {args.gg}", file=sys.stderr)
            return 2
        mm = mismatch_gg_vs_heatmap(gg, bucket, walls, top_n=args.top)
        reports.append({
            "source": f"mismatch({args.heatmap.name} vs {args.gg.name})",
            "mismatch": mm,
        })

    if args.bottlenecks:
        # bottlenecks: можно из heatmap.txt (есть walls) или из map .json
        if args.bottlenecks.suffix == ".json":
            sys.path.insert(0, str(Path(__file__).resolve().parent))
            from analyze_run import load_map  # type: ignore
            rows, cols, free = load_map(args.bottlenecks)
            walls = [[not free[r][c] for c in range(cols)] for r in range(rows)]
        else:
            _, walls = parse_heatmap(args.bottlenecks, args.palette, args.heatmap_kind)
        bottlenecks = detect_bottlenecks(walls)
        free_count = sum(1 for r in walls for w in r if not w)
        reports.append({
            "source": f"bottlenecks({args.bottlenecks.name})",
            "bottlenecks_count": len(bottlenecks),
            "bottlenecks_pct": (len(bottlenecks) / free_count * 100.0) if free_count else 0.0,
            "bottlenecks_sample": bottlenecks[:args.top],
        })

    for in_path in args.inputs:
        if not in_path.is_file():
            print(f"skip (not a file): {in_path}", file=sys.stderr)
            continue
        bucket, walls = parse_heatmap(in_path, args.palette, args.heatmap_kind)
        rows = len(bucket)
        cols = len(bucket[0]) if rows else 0
        free_count = sum(1 for r in walls for w in r if not w)
        wall_count = rows * cols - free_count
        hist = bucket_histogram(bucket, walls, args.palette)
        top = top_hot_cells(bucket, walls, args.top)
        reports.append({
            "source": str(in_path),
            "shape": {"rows": rows, "cols": cols, "free": free_count, "walls": wall_count},
            "histogram": hist["histogram"],
            "top_hot": top,
        })

    if not reports:
        ap.error("no inputs provided (give files or --diff / --gg+--heatmap / --bottlenecks)")

    if args.json:
        # tuple → list для JSON-сериализации
        for rep in reports:
            if "top_hot" in rep:
                rep["top_hot"] = [{"bucket": v, "row": r, "col": c} for v, r, c in rep["top_hot"]]
        print(json.dumps(reports, ensure_ascii=False, indent=2))
    else:
        for rep in reports:
            print(render_text_summary(rep, args.palette))
            print()
    return 0


if __name__ == "__main__":
    sys.exit(main())
