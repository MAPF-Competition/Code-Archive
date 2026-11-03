#!/usr/bin/env python3
"""Создаёт стартовый GG-файл с весами=1 в `solution/guidance_graphs/<map>.txt`.

Bridge (`solution/src/bridge/shared_env_bridge.cpp::ensure_backend`) после
построения GraphGuidance автоматически подхватывает файл по этому пути
(если LORR_LOAD_GG не задан явно). Это позволяет редактировать GG в
`gg_viz/<scenario>/editor.html`, сохранять туда и сразу запускать
бенч/lifelong без env-флагов.

Имя файла = basename map_name из json'а карты, без расширения `.map`.
Например `example_problems/warehouse.domain/fulfill-A.json` ссылается на
`warehouse_long_corridor_large.map` → `solution/guidance_graphs/warehouse_long_corridor_large.txt`.

Формат — тот же что у `LORR_DUMP_GG` / `editor.html → Save`:

```
MAP_TYPE <enum>
MAP_NAME <basename>.map
GUIDANCE_ENABLED 1
ROWS <r>
COLS <c>
MAP_GRID
<r строк по c символов: '.'=free, '@'=wall>
GG
<r> <c>
<r*c чисел>   # 16 строк = 4 dir × 4 action
...
```

Все 16 plane'ов заполнены весом=1 (включая стены — bridge при загрузке
рендерит их как @ из MAP_GRID, веса в стенах не используются).

Примеры:

  # одна карта по alias из benchmark.py
  python3 scripts/init_gg.py fulfill-A

  # все 11 серверных карт сразу
  python3 scripts/init_gg.py --all

  # перезаписать существующие файлы
  python3 scripts/init_gg.py fulfill-A --force

  # произвольный input.json
  python3 scripts/init_gg.py --json example_problems/maze.domain/maze-example_50.json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


# Алиасы → input.json (та же таблица что в scripts/visualize_gg.py).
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

# Эвристика map_name → MapType (та же что в bridge::infer_map_type_from_map_basename).
def infer_map_type(map_name: str) -> str:
    s = map_name.lower()
    if "scene_mp" in s:
        return "IRON_HARVEST"
    if "boston" in s:
        return "CITY"
    if "orz900" in s:
        return "GAME"
    if "warehouse" in s:
        return "WAREHOUSE"
    if "simple" in s:
        return "SIMPLE"
    if "room-" in s or "room_" in s:
        return "ROOM"
    if "maze-" in s or "maze_" in s:
        return "MAZE"
    if "random-" in s:
        return "RANDOM"
    return "UNDEFINED"


def repo_root() -> Path:
    return Path(__file__).resolve().parent.parent


def load_map_grid(json_path: Path) -> tuple[str, int, int, list[str]]:
    """Возвращает (map_basename, rows, cols, grid).

    grid — список строк по cols символов: '.' = free, '@' = wall.
    """
    repo = repo_root()
    cfg = json.loads(json_path.read_text())
    map_rel = cfg["mapFile"]
    json_dir = json_path.parent
    map_path = (json_dir / map_rel).resolve()
    if not map_path.exists():
        # Иногда mapFile прописан относительно repo root.
        map_path = (repo / map_rel).resolve()
    if not map_path.exists():
        raise FileNotFoundError(f"map file not found: {map_rel} (json={json_path})")

    text = map_path.read_text()
    lines = text.splitlines()
    if not lines:
        raise ValueError(f"empty map file: {map_path}")

    # Формат octile:
    #   type octile
    #   height <h>
    #   width <w>
    #   map
    #   <h строк по w символов>
    rows = cols = -1
    map_start = -1
    for i, line in enumerate(lines):
        ls = line.strip().lower()
        if ls.startswith("height "):
            rows = int(ls.split()[1])
        elif ls.startswith("width "):
            cols = int(ls.split()[1])
        elif ls == "map":
            map_start = i + 1
            break
    if rows < 0 or cols < 0 or map_start < 0:
        raise ValueError(f"unexpected map format: {map_path}")
    grid = []
    for r in range(rows):
        line = lines[map_start + r]
        if len(line) < cols:
            line = line + "." * (cols - len(line))
        # Любой символ != '.' считаем стеной (как у octile-конвенции '@', 'T', 'O' и т.п.).
        normalized = "".join("." if ch == "." else "@" for ch in line[:cols])
        grid.append(normalized)
    return map_path.name, rows, cols, grid


def write_starter_gg(out_path: Path, map_name: str, rows: int, cols: int, grid: list[str]) -> None:
    """Пишет starter GG со всеми весами=1.

    Формат идентичен `LORR_DUMP_GG` и `editor.html → Save`.
    Bridge принимает любой плоский файл с маркером `GG\\n` (см.
    shared_env_bridge.cpp::ensure_backend → try_load_gg).
    """
    out_path.parent.mkdir(parents=True, exist_ok=True)
    map_type = infer_map_type(map_name)
    weights_line = " ".join(["1"] * (rows * cols))
    lines: list[str] = []
    lines.append(f"MAP_TYPE {map_type}")
    lines.append(f"MAP_NAME {map_name}")
    lines.append("GUIDANCE_ENABLED 1")
    lines.append(f"ROWS {rows}")
    lines.append(f"COLS {cols}")
    lines.append("MAP_GRID")
    lines.extend(grid)
    lines.append("GG")
    lines.append(f"{rows} {cols}")
    # 16 строк (4 dir × 4 action), каждая по rows*cols значений = 1.
    for _ in range(16):
        lines.append(weights_line)
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def starter_path_for_map_name(map_name: str) -> Path:
    """`solution/guidance_graphs/<basename без расширения>.txt`."""
    stem = Path(map_name).stem
    return repo_root() / "solution" / "guidance_graphs" / f"{stem}.txt"


def process_one(json_path: Path, force: bool, dry_run: bool) -> bool:
    """Создать starter-GG для одного input.json. True если файл записан."""
    try:
        map_name, rows, cols, grid = load_map_grid(json_path)
    except Exception as e:
        sys.stderr.write(f"[init_gg] FAIL {json_path}: {e}\n")
        return False
    out_path = starter_path_for_map_name(map_name)
    rel_out = out_path.relative_to(repo_root())
    if out_path.exists() and not force:
        print(f"[init_gg] skip {rel_out} (exists; use --force to overwrite)")
        return False
    if dry_run:
        print(f"[init_gg] would write {rel_out} ({rows}x{cols}, map={map_name})")
        return False
    write_starter_gg(out_path, map_name, rows, cols, grid)
    print(f"[init_gg] wrote  {rel_out} ({rows}x{cols}, map_type={infer_map_type(map_name)})")
    return True


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("maps", nargs="*", help="alias из SERVER_MAPS: " + ", ".join(sorted(SERVER_MAPS.keys())))
    ap.add_argument("--all", action="store_true", help="все 11 серверных карт")
    ap.add_argument("--json", type=Path, action="append", default=[], help="произвольный input.json (можно повторять)")
    ap.add_argument("--force", action="store_true", help="перезаписать существующие файлы")
    ap.add_argument("--dry-run", action="store_true", help="только показать что будет сделано")
    args = ap.parse_args()

    repo = repo_root()
    targets: list[Path] = []
    if args.all:
        for rel in SERVER_MAPS.values():
            targets.append(repo / rel)
    for name in args.maps:
        if name not in SERVER_MAPS:
            ap.error(f"unknown map alias: {name!r} (known: {', '.join(sorted(SERVER_MAPS.keys()))})")
        targets.append(repo / SERVER_MAPS[name])
    for jp in args.json:
        targets.append(jp if jp.is_absolute() else (Path.cwd() / jp).resolve())
    if not targets:
        ap.error("nothing to do — pass map alias(es), --all, or --json PATH")

    written = 0
    for tp in targets:
        if not tp.exists():
            sys.stderr.write(f"[init_gg] missing input.json: {tp}\n")
            continue
        if process_one(tp, args.force, args.dry_run):
            written += 1
    print(f"[init_gg] done: {written} file(s) written" + (" (dry-run)" if args.dry_run else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
