#!/usr/bin/env python3
"""Свод EPIBTX depth × (STEP vs SYNC_STEP) по A/B variant-датасету.

Читает CSV бенча (scripts/benchmark.py --scenario-group ab
--planners EPIBTX(3..5) --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP) и печатает:
  • per-scenario таблицу finished для каждого (depth, mode);
  • дельту SYNC−STEP в % на каждый (scenario, depth) — честная нормировка вместо
    суммы raw finished (short-haul-варианты на порядок больше по числу);
  • агрегаты: медиана/среднее дельты по depth, счётчик побед STEP/SYNC;
  • лучший (depth, mode) на сценарий.

Usage: python3 scripts/analyze_ab_step_sync.py [path/to/results.csv]
"""

from __future__ import annotations

import csv
import re
import sys
from collections import defaultdict
from pathlib import Path
from statistics import mean, median


SCENARIO_ORDER = [
    "maze-A", "maze-A-1", "maze-A-2", "maze-A-3", "maze-A-4",
    "maze-B", "maze-B-1", "maze-B-2", "maze-B-3", "maze-B-4",
    "room-A", "room-A-1", "room-A-2", "room-A-3", "room-A-4",
    "room-B", "room-B-1", "room-B-2", "room-B-3", "room-B-4",
]

_MODE_RE = re.compile(r"planner_mode=(\w+)")
_DEPTH_RE = re.compile(r"EPIBTX\((\d+)\)")


def parse_rows(csv_path: Path):
    # (scenario, depth, mode) -> finished
    data: dict[tuple[str, int, str], int] = {}
    with csv_path.open() as f:
        for row in csv.DictReader(f):
            planner = row["planner type"]
            depth_m = _DEPTH_RE.search(planner)
            mode_m = _MODE_RE.search(planner)
            if not depth_m or not mode_m:
                continue
            depth = int(depth_m.group(1))
            mode = mode_m.group(1)
            try:
                finished = int(row["finished tasks"])
            except (ValueError, KeyError):
                continue
            data[(row["scenario"], depth, mode)] = finished
    return data


def main() -> int:
    csv_path = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(
        "bench_results/ab_epibtx_step_vs_sync/results.csv"
    )
    data = parse_rows(csv_path)
    depths = sorted({d for (_, d, _) in data})

    scenarios = [s for s in SCENARIO_ORDER if any((s, d, m) in data for d in depths for m in ("STEP", "SYNC_STEP"))]
    extra = sorted({s for (s, _, _) in data} - set(SCENARIO_ORDER))
    scenarios += extra

    header = ["scenario"]
    for d in depths:
        header += [f"d{d}·STEP", f"d{d}·SYNC", f"d{d}·Δ%"]
    print("  ".join(f"{h:>11}" for h in header))

    deltas_by_depth: dict[int, list[float]] = defaultdict(list)
    wins = {"STEP": 0, "SYNC_STEP": 0, "tie": 0}
    best_per_scenario: dict[str, tuple[int, str, int]] = {}

    for s in scenarios:
        cells = [f"{s:>11}"]
        best = (-1, "", -1)  # finished, label, depth
        for d in depths:
            step = data.get((s, d, "STEP"))
            sync = data.get((s, d, "SYNC_STEP"))
            if step is None or sync is None:
                cells += [f"{'?':>11}"] * 3
                continue
            delta = 100.0 * (sync - step) / step if step else 0.0
            deltas_by_depth[d].append(delta)
            if abs(sync - step) <= max(2, 0.005 * step):
                wins["tie"] += 1
            elif sync > step:
                wins["SYNC_STEP"] += 1
            else:
                wins["STEP"] += 1
            for label, val in (("STEP", step), ("SYNC_STEP", sync)):
                if val > best[0]:
                    best = (val, f"d{d}·{'SYNC' if label=='SYNC_STEP' else 'STEP'}", d)
            cells += [f"{step:>11}", f"{sync:>11}", f"{delta:>+10.1f}"]
        best_per_scenario[s] = best
        print("  ".join(cells))

    print()
    print("=== SYNC_STEP − STEP, дельта % (положит. = SYNC лучше) ===")
    for d in depths:
        ds = deltas_by_depth[d]
        if ds:
            print(f"  depth {d}: mean={mean(ds):+.2f}%  median={median(ds):+.2f}%  "
                  f"n={len(ds)}  [min={min(ds):+.1f}, max={max(ds):+.1f}]")
    print()
    print(f"=== per-(scenario,depth) wins ===  STEP={wins['STEP']}  "
          f"SYNC_STEP={wins['SYNC_STEP']}  tie={wins['tie']}")
    print()
    print("=== лучший (depth, mode) на сценарий (по finished) ===")
    for s in scenarios:
        val, label, _ = best_per_scenario[s]
        print(f"  {s:>11}: {label:>9}  finished={val}")

    # Лучшая единая политика: суммарный ранг. Для каждого сценария нормируем
    # finished к max по этому сценарию, усредняем по (depth,mode).
    norm: dict[tuple[int, str], list[float]] = defaultdict(list)
    for s in scenarios:
        vals = {(d, m): data[(s, d, m)] for d in depths for m in ("STEP", "SYNC_STEP") if (s, d, m) in data}
        if not vals:
            continue
        top = max(vals.values())
        for key, v in vals.items():
            norm[key].append(v / top if top else 0.0)
    print()
    print("=== средняя нормир. эффективность (finished / best-в-сценарии), выше=лучше ===")
    ranked = sorted(norm.items(), key=lambda kv: -mean(kv[1]))
    for (d, m), scores in ranked:
        tag = f"d{d}·{'SYNC' if m=='SYNC_STEP' else 'STEP'}"
        print(f"  {tag:>9}: {mean(scores):.4f}  (n={len(scores)})")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
