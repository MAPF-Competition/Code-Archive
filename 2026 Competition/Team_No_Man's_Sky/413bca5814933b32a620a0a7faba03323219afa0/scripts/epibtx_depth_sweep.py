#!/usr/bin/env python3
"""Агрегатор depth-свипа EPIBT-family: benchmark_results.csv -> обогащённые JSON + CSV.

Берёт плоский `logs/benchmark_results.csv` (вывод benchmark.py), отбирает строки
планировщика вида `NAME(N)` (напр. `EPIBTX(4)`, `EPIBTX_LNS(5)`), группирует по
planner-base (EPIBTX / EPIBTX_LNS / …), глубине N (= LORR_EPIBT_DEPTH) и
map-type группе (simple / tunnel / dense), считает:

  * скорость планнера/шедулера/исполнителя и внутренности EPIBTX-солвера
    (calls, recursion, solve_ms), чтобы видеть, во что обходится рост глубины;
  * качество решения (motion_ratio, f_reject, congestion, dead-tick, stuck,
    реассайн, недозакрытые задачи) — "насколько удачно нарешал";
  * производные метрики свипа: Δfinished vs минимальной глубины базы, во сколько
    раз вырос planner-ms, эффективность (задач на мс solve), стоимость одного
    уровня просмотра (solve_ms / depth).

Пишет:
  * <out>.json            — полная вложенная структура (cells + по базам/группам);
  * <out>_cells.csv       — одна строка на (planner_base, depth, scenario);
  * <out>_groups.csv      — одна строка на (planner_base, group, depth).

CLI:
    python3 scripts/epibtx_depth_sweep.py \
        [--csv logs/benchmark_results.csv] \
        [--out bench_results/epibtx_depth_sweep]

Депенденси нет (только stdlib). Сборка/бенч проекта тут не запускается —
это пост-обработка уже стянутого CSV.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
from collections import defaultdict
from pathlib import Path
from typing import Optional


PLANNER_SPEC_RE = re.compile(r"^([A-Z0-9_]+)\((\d+)\)(.*)$")


def scenario_group(scenario: str) -> str:
    """map-type группа сценария по его имени (см. run_remote.md)."""
    if scenario.startswith("simple-"):
        return "simple"
    if scenario.startswith("tunnel-"):
        return "tunnel"
    if scenario.startswith(("maze-", "room-", "rand-")):
        return "dense"
    return "other"


def to_float(value: Optional[str]) -> Optional[float]:
    """Парс ячейки CSV в float; пусто/'nan'/мусор -> None."""
    if value is None:
        return None
    text = value.strip()
    if text == "" or text.lower() == "nan":
        return None
    try:
        result = float(text)
    except ValueError:
        return None
    if math.isnan(result):
        return None
    return result


def to_int(value: Optional[str]) -> Optional[int]:
    parsed = to_float(value)
    if parsed is None:
        return None
    return int(parsed)


def safe_ratio(numerator: Optional[float], denominator: Optional[float]) -> Optional[float]:
    if numerator is None or denominator is None or denominator == 0:
        return None
    return numerator / denominator


def round_opt(value: Optional[float], digits: int) -> Optional[float]:
    if value is None:
        return None
    return round(value, digits)


# Имя поля в выходе -> имя колонки в benchmark_results.csv.
CELL_FIELD_TO_CSV = {
    "agents": "agents num",
    "steps": "steps num",
    "plan_budget_ms": "plan budget (ms)",
    "finished": "finished tasks",
    "throughput": "throughput",
    "step_ms": "avg step time (ms)",
    "scheduler_ms": "avg scheduler time (ms)",
    "planner_ms": "avg planner time (ms)",
    "executor_ms": "avg executor time (ms)",
    "schedule_errors": "schedule errors",
    "planner_errors": "planner errors",
    "pos_miss_pct": "pos miss %",
    "node_miss_pct": "node miss %",
    "exit_code": "exit code",
    "wall_s": "wall time (s)",
    # внутренности EPIBTX-солвера
    "solver_calls": "planner.epibtx.calls",
    "solver_recursion_avg": "planner.epibtx.recursion_avg",
    "solver_recursion_max": "planner.epibtx.recursion_max",
    "solver_planned_wait_share": "planner.epibtx.planned_wait_share",
    "solver_solve_ms_avg": "planner.epibtx.solve_ms_avg",
    "solver_solve_ms_max": "planner.epibtx.solve_ms_max",
    # качество движения / решения
    "motion_ratio": "motion.motion_ratio",
    "rotation_overhead": "motion.rotation_overhead",
    "dead_tick_fraction": "motion.dead_tick_fraction",
    "stuck_agent_pct_500t": "motion.stuck_agent_pct_500t",
    "congestion_share_of_wait": "motion.congestion_share_of_wait",
    "planner_f_reject_rate": "planner.f_reject_rate",
    "planner_wait_share": "planner.wait_share",
    # сторона шедулера
    "reassignment_rate": "scheduler.reassignment_rate",
    "unfinished_task_pct": "scheduler.unfinished_task_pct",
    "avg_service_ticks": "scheduler.avg_service_ticks",
    "zero_task_pct": "scheduler.zero_task_pct",
    "idle_agent_share": "scheduler.idle_agent_share",
}

INT_FIELDS = {
    "agents",
    "steps",
    "plan_budget_ms",
    "finished",
    "schedule_errors",
    "planner_errors",
    "exit_code",
    "solver_calls",
    "solver_recursion_max",
}


def parse_cells(csv_path: Path) -> list[dict]:
    """Читает CSV, оставляет только строки NAME(N), раскладывает в список ячеек."""
    cells: list[dict] = []
    with csv_path.open(newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            planner_type = (row.get("planner type") or "").strip()
            match = PLANNER_SPEC_RE.match(planner_type)
            if not match:
                continue
            planner_base = match.group(1)
            depth = int(match.group(2))
            config_suffix = match.group(3)
            scenario = (row.get("scenario") or "").strip()
            cell: dict = {
                "planner_base": planner_base,
                "scenario": scenario,
                "group": scenario_group(scenario),
                "depth": depth,
                "config_suffix": config_suffix,
                "planner": planner_type,
            }
            for field, csv_col in CELL_FIELD_TO_CSV.items():
                if field in INT_FIELDS:
                    cell[field] = to_int(row.get(csv_col))
                else:
                    cell[field] = to_float(row.get(csv_col))
            cells.append(cell)
    return cells


def enrich_with_derived(cells: list[dict]) -> None:
    """Добавляет производные метрики свипа в каждую ячейку (in-place).

    Baseline для дельт — минимальная глубина в пределах той же
    (planner_base, config_suffix, scenario).
    """
    baseline_by_key: dict[tuple[str, str, str], dict] = {}
    for cell in cells:
        key = (cell["planner_base"], cell["config_suffix"], cell["scenario"])
        current = baseline_by_key.get(key)
        if current is None or cell["depth"] < current["depth"]:
            baseline_by_key[key] = cell

    for cell in cells:
        depth = cell["depth"]
        solve_ms = cell.get("solver_solve_ms_avg")
        finished = cell.get("finished")
        planner_ms = cell.get("planner_ms")

        cell["solve_ms_per_level"] = round_opt(safe_ratio(solve_ms, float(depth)), 6)
        cell["finished_per_solve_ms"] = round_opt(safe_ratio(
            float(finished) if finished is not None else None, solve_ms), 3)

        base = baseline_by_key[(cell["planner_base"], cell["config_suffix"], cell["scenario"])]
        base_depth = base["depth"]
        base_finished = base.get("finished")
        base_planner_ms = base.get("planner_ms")
        base_solve_ms = base.get("solver_solve_ms_avg")

        cell["baseline_depth"] = base_depth
        if depth == base_depth:
            cell["d_finished_abs"] = 0 if finished is not None else None
            cell["d_finished_pct"] = 0.0 if finished is not None else None
            cell["planner_ms_x"] = 1.0 if planner_ms is not None else None
            cell["solve_ms_x"] = 1.0 if solve_ms is not None else None
        else:
            if finished is not None and base_finished is not None:
                cell["d_finished_abs"] = finished - base_finished
                cell["d_finished_pct"] = round_opt(
                    safe_ratio((finished - base_finished) * 100.0, float(base_finished)), 2)
            else:
                cell["d_finished_abs"] = None
                cell["d_finished_pct"] = None
            cell["planner_ms_x"] = round_opt(safe_ratio(planner_ms, base_planner_ms), 3)
            cell["solve_ms_x"] = round_opt(safe_ratio(solve_ms, base_solve_ms), 3)


# Поля, агрегируемые суммой (по группе сценариев).
GROUP_SUM_FIELDS = ["finished", "schedule_errors", "planner_errors", "solver_calls"]
# Поля, агрегируемые средним.
GROUP_MEAN_FIELDS = [
    "throughput", "step_ms", "scheduler_ms", "planner_ms", "executor_ms",
    "solver_recursion_avg", "solver_solve_ms_avg", "solver_solve_ms_max",
    "solver_planned_wait_share", "motion_ratio", "rotation_overhead",
    "dead_tick_fraction", "stuck_agent_pct_500t", "congestion_share_of_wait",
    "planner_f_reject_rate", "planner_wait_share", "reassignment_rate",
    "unfinished_task_pct", "avg_service_ticks", "zero_task_pct",
    "idle_agent_share", "pos_miss_pct", "node_miss_pct",
]


def mean_opt(values: list[Optional[float]]) -> Optional[float]:
    present = [v for v in values if v is not None]
    if not present:
        return None
    return sum(present) / len(present)


def aggregate_groups(cells: list[dict]) -> dict:
    """Сводит ячейки в {planner_base: {group: {depth: summary}}} + псевдогруппа ALL.

    Учитываем только config_suffix == "" (чистый depth-свип). Если в CSV есть
    env-sweep-варианты (EPIBTX(3)[...]), они в агрегацию по группам не попадают,
    чтобы не суммировать один сценарий многократно.
    """
    clean = [c for c in cells if c["config_suffix"] == ""]

    buckets: dict[tuple[str, str, int], list[dict]] = defaultdict(list)
    for cell in clean:
        base = cell["planner_base"]
        buckets[(base, cell["group"], cell["depth"])].append(cell)
        buckets[(base, "ALL", cell["depth"])].append(cell)

    aggregates: dict[str, dict[str, dict[str, dict]]] = defaultdict(
        lambda: defaultdict(dict))
    for (base, group, depth), group_cells in buckets.items():
        summary: dict = {
            "planner_base": base,
            "group": group,
            "depth": depth,
            "scenarios": len(group_cells),
        }
        for field in GROUP_SUM_FIELDS:
            present = [c[field] for c in group_cells if c.get(field) is not None]
            summary[f"{field}_total"] = sum(present) if present else None
        for field in GROUP_MEAN_FIELDS:
            summary[f"{field}_mean"] = round_opt(
                mean_opt([c.get(field) for c in group_cells]), 6)
        aggregates[base][group][str(depth)] = summary

    # Δfinished_total группы vs минимальная глубина той же (base, group).
    for base, by_group in aggregates.items():
        for group, by_depth in by_group.items():
            depths = sorted(int(d) for d in by_depth)
            if not depths:
                continue
            base_depth = depths[0]
            base_total = by_depth[str(base_depth)].get("finished_total")
            for summary in by_depth.values():
                total = summary.get("finished_total")
                summary["baseline_depth"] = base_depth
                if total is not None and base_total:
                    summary["d_finished_total_abs"] = total - base_total
                    summary["d_finished_total_pct"] = round(
                        (total - base_total) * 100.0 / base_total, 2)
                else:
                    summary["d_finished_total_abs"] = None
                    summary["d_finished_total_pct"] = None
    # defaultdict -> dict для чистого JSON.
    return {base: {g: dict(d) for g, d in by_group.items()}
            for base, by_group in aggregates.items()}


def best_depth_by_group(aggregates: dict) -> dict:
    """Глубина, максимизирующая finished_total, для каждой (base, group)."""
    best: dict[str, dict[str, Optional[int]]] = {}
    for base, by_group in aggregates.items():
        best[base] = {}
        for group, by_depth in by_group.items():
            candidates = [
                (summary.get("finished_total"), int(depth_str))
                for depth_str, summary in by_depth.items()
                if summary.get("finished_total") is not None
            ]
            best[base][group] = max(candidates)[1] if candidates else None
    return best


CELL_CSV_COLUMNS = [
    "planner_base", "group", "scenario", "depth", "config_suffix", "agents",
    "finished", "throughput", "d_finished_abs", "d_finished_pct",
    "planner_ms", "planner_ms_x", "scheduler_ms", "executor_ms", "step_ms",
    "solver_calls", "solver_recursion_avg", "solver_recursion_max",
    "solver_solve_ms_avg", "solver_solve_ms_max", "solve_ms_x",
    "solve_ms_per_level", "finished_per_solve_ms", "solver_planned_wait_share",
    "motion_ratio", "rotation_overhead", "planner_f_reject_rate",
    "planner_wait_share", "congestion_share_of_wait", "dead_tick_fraction",
    "stuck_agent_pct_500t", "reassignment_rate", "unfinished_task_pct",
    "avg_service_ticks", "zero_task_pct", "idle_agent_share",
    "pos_miss_pct", "node_miss_pct", "schedule_errors", "planner_errors",
    "exit_code", "wall_s", "baseline_depth",
]


def write_cells_csv(cells: list[dict], path: Path) -> None:
    ordered = sorted(cells, key=lambda c: (
        c["planner_base"], c["group"], c["config_suffix"], c["scenario"], c["depth"]))
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=CELL_CSV_COLUMNS, extrasaction="ignore")
        writer.writeheader()
        for cell in ordered:
            writer.writerow(cell)


def write_groups_csv(aggregates: dict, path: Path) -> None:
    rows: list[dict] = []
    for base in sorted(aggregates):
        for group in sorted(aggregates[base]):
            for depth_str in sorted(aggregates[base][group], key=int):
                rows.append(aggregates[base][group][depth_str])
    columns = ["planner_base", "group", "depth", "scenarios", "finished_total",
               "d_finished_total_abs", "d_finished_total_pct", "throughput_mean",
               "planner_ms_mean", "scheduler_ms_mean", "executor_ms_mean",
               "solver_solve_ms_avg_mean", "solver_recursion_avg_mean",
               "motion_ratio_mean", "planner_f_reject_rate_mean",
               "congestion_share_of_wait_mean", "dead_tick_fraction_mean",
               "stuck_agent_pct_500t_mean", "reassignment_rate_mean",
               "unfinished_task_pct_mean", "avg_service_ticks_mean",
               "schedule_errors_total", "planner_errors_total",
               "solver_calls_total", "baseline_depth"]
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def build_report(csv_path: Path) -> tuple[list[dict], dict]:
    cells = parse_cells(csv_path)
    enrich_with_derived(cells)
    aggregates = aggregate_groups(cells)
    report = {
        "source_csv": str(csv_path),
        "planners": sorted({c["planner_base"] for c in cells}),
        "depths": sorted({c["depth"] for c in cells}),
        "groups": sorted({c["group"] for c in cells}),
        "cell_count": len(cells),
        "by_group": aggregates,
        "best_depth_by_group": best_depth_by_group(aggregates),
        "cells": sorted(cells, key=lambda c: (
            c["planner_base"], c["group"], c["config_suffix"], c["scenario"], c["depth"])),
    }
    return cells, report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--csv", default="logs/benchmark_results.csv",
                        help="входной benchmark_results.csv (дефолт logs/benchmark_results.csv)")
    parser.add_argument("--out", default="bench_results/epibtx_depth_sweep",
                        help="префикс выходных файлов (.json / _cells.csv / _groups.csv)")
    args = parser.parse_args()

    csv_path = Path(args.csv)
    if not csv_path.exists():
        parser.error(f"CSV не найден: {csv_path}")

    cells, report = build_report(csv_path)
    if not cells:
        print(f"[depth-sweep] в {csv_path} нет строк NAME(N) — нечего агрегировать.")
        return 1

    out_prefix = Path(args.out)
    out_prefix.parent.mkdir(parents=True, exist_ok=True)
    json_path = out_prefix.with_suffix(".json")
    cells_csv = out_prefix.parent / f"{out_prefix.name}_cells.csv"
    groups_csv = out_prefix.parent / f"{out_prefix.name}_groups.csv"

    json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False))
    write_cells_csv(cells, cells_csv)
    write_groups_csv(report["by_group"], groups_csv)

    print(f"[depth-sweep] planners={report['planners']} depths={report['depths']} "
          f"cells={report['cell_count']}")
    print(f"[depth-sweep] best depth by finished_total: {report['best_depth_by_group']}")
    print(f"[depth-sweep] wrote {json_path}")
    print(f"[depth-sweep] wrote {cells_csv}")
    print(f"[depth-sweep] wrote {groups_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
