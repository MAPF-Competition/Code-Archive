#!/usr/bin/env python3
"""Summarize benchmark task completions by early/mid/late simulation stage."""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path


STAGES = ("early", "mid", "late")


def read_cases(path: Path) -> list[dict[str, str]]:
    cases: list[dict[str, str]] = []
    with path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.reader(fh, delimiter="\t")
        for row in reader:
            if not row or not row[0] or row[0].startswith("#"):
                continue
            if len(row) < 3:
                raise ValueError(f"bad case row in {path}: {row!r}")
            cases.append(
                {
                    "case_id": row[0],
                    "input_file": row[1],
                    "simulation_time": row[2],
                    "note": row[3] if len(row) > 3 else "",
                }
            )
    return cases


def stage_for_timestep(timestep: int, bounds: list[int]) -> str | None:
    if bounds[0] <= timestep < bounds[1]:
        return "early"
    if bounds[1] <= timestep < bounds[2]:
        return "mid"
    if bounds[2] <= timestep < bounds[3]:
        return "late"
    return None


def summarize_case(case_id: str, simulation_time: int, output_json: Path) -> dict[str, object]:
    if not output_json.exists():
        return {
            "case_id": case_id,
            "simulation_time": simulation_time,
            "status": "missing_output",
        }

    payload = json.loads(output_json.read_text(encoding="utf-8"))
    total_finished = int(payload.get("numTaskFinished") or 0)
    tasks = payload.get("tasks") or []
    events = payload.get("events") or []

    task_errand_count: dict[int, int] = {}
    task_release_time: dict[int, int] = {}
    for task in tasks:
        if not isinstance(task, list) or len(task) < 3:
            continue
        task_id = int(task[0])
        task_release_time[task_id] = int(task[1])
        task_errand_count[task_id] = len(task[2]) // 2

    bounds = [0, simulation_time // 3, (2 * simulation_time) // 3, simulation_time + 1]
    finished_by_stage = {stage: 0 for stage in STAGES}
    revealed_by_stage = {stage: 0 for stage in STAGES}
    completion_times: list[int] = []
    completed_tasks: set[int] = set()

    for task_id, release_time in task_release_time.items():
        stage = stage_for_timestep(release_time, bounds)
        if stage is not None:
            revealed_by_stage[stage] += 1

    for event in events:
        if not isinstance(event, list) or len(event) < 4:
            continue
        timestep = int(event[0])
        task_id = int(event[2])
        sequence_id = int(event[3])
        if task_id in completed_tasks:
            continue
        if task_errand_count.get(task_id) != sequence_id:
            continue
        stage = stage_for_timestep(timestep, bounds)
        if stage is None:
            continue
        finished_by_stage[stage] += 1
        completion_times.append(timestep)
        completed_tasks.add(task_id)

    stage_widths = {
        "early": bounds[1] - bounds[0],
        "mid": bounds[2] - bounds[1],
        "late": bounds[3] - bounds[2],
    }
    counted_finished = sum(finished_by_stage.values())
    result: dict[str, object] = {
        "case_id": case_id,
        "simulation_time": simulation_time,
        "status": "ok",
        "numTaskFinished": total_finished,
        "countedFinishedFromEvents": counted_finished,
        "stageBounds": {
            "early": [bounds[0], bounds[1] - 1],
            "mid": [bounds[1], bounds[2] - 1],
            "late": [bounds[2], bounds[3] - 1],
        },
    }

    cumulative = 0
    for stage in STAGES:
        finished = finished_by_stage[stage]
        cumulative += finished
        width = max(1, stage_widths[stage])
        result[f"{stage}Finished"] = finished
        result[f"{stage}FinishedPct"] = (finished / total_finished) if total_finished else 0.0
        result[f"{stage}FinishedPer100Ticks"] = finished * 100.0 / width
        result[f"{stage}Revealed"] = revealed_by_stage[stage]
        result[f"{stage}CumulativeFinished"] = cumulative

    if completion_times:
        result["firstCompletionTimestep"] = min(completion_times)
        result["lastCompletionTimestep"] = max(completion_times)
        result["meanCompletionTimestep"] = sum(completion_times) / len(completion_times)
    else:
        result["firstCompletionTimestep"] = None
        result["lastCompletionTimestep"] = None
        result["meanCompletionTimestep"] = None

    if counted_finished != total_finished:
        result["status"] = "event_count_mismatch"

    return result


def fmt_float(value: object, digits: int = 3) -> str:
    if value is None:
        return ""
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return str(value)


def write_csv(path: Path, rows: list[dict[str, object]]) -> None:
    fieldnames = [
        "case_id",
        "simulation_time",
        "status",
        "numTaskFinished",
        "countedFinishedFromEvents",
        "earlyFinished",
        "midFinished",
        "lateFinished",
        "earlyFinishedPct",
        "midFinishedPct",
        "lateFinishedPct",
        "earlyFinishedPer100Ticks",
        "midFinishedPer100Ticks",
        "lateFinishedPer100Ticks",
        "earlyRevealed",
        "midRevealed",
        "lateRevealed",
        "earlyCumulativeFinished",
        "midCumulativeFinished",
        "lateCumulativeFinished",
        "firstCompletionTimestep",
        "meanCompletionTimestep",
        "lastCompletionTimestep",
    ]
    with path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key) for key in fieldnames})


def write_markdown(path: Path, rows: list[dict[str, object]]) -> None:
    lines = [
        "# Stage Baseline Summary",
        "",
        "Stages are thirds of the simulation horizon. For 5000-tick cases, the buckets are `0-1665`, `1666-3332`, and `3333-5000`.",
        "",
        "| Case | Sim Time | Status | Total | Early | Mid | Late | Early/100 | Mid/100 | Late/100 | First | Mean | Last |",
        "|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in rows:
        lines.append(
            "| {case_id} | {simulation_time} | {status} | {total} | {early} | {mid} | {late} | {early_rate} | {mid_rate} | {late_rate} | {first} | {mean} | {last} |".format(
                case_id=row.get("case_id", ""),
                simulation_time=row.get("simulation_time", ""),
                status=row.get("status", ""),
                total=row.get("numTaskFinished", ""),
                early=row.get("earlyFinished", ""),
                mid=row.get("midFinished", ""),
                late=row.get("lateFinished", ""),
                early_rate=fmt_float(row.get("earlyFinishedPer100Ticks")),
                mid_rate=fmt_float(row.get("midFinishedPer100Ticks")),
                late_rate=fmt_float(row.get("lateFinishedPer100Ticks")),
                first=fmt_float(row.get("firstCompletionTimestep")),
                mean=fmt_float(row.get("meanCompletionTimestep")),
                last=fmt_float(row.get("lastCompletionTimestep")),
            )
        )
    lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


def main(argv: list[str]) -> int:
    if len(argv) != 3:
        print("usage: summarize_stage_baseline.py <cases_file> <output_root>", file=sys.stderr)
        return 2

    cases_file = Path(argv[1])
    output_root = Path(argv[2])
    rows: list[dict[str, object]] = []
    for case in read_cases(cases_file):
        case_id = case["case_id"]
        simulation_time = int(case["simulation_time"])
        output_json = output_root / "json" / f"{case_id}.json"
        rows.append(summarize_case(case_id, simulation_time, output_json))

    output_root.mkdir(parents=True, exist_ok=True)
    write_csv(output_root / "stage_summary.csv", rows)
    write_markdown(output_root / "stage_summary.md", rows)
    print(f"Stage summary CSV: {output_root / 'stage_summary.csv'}")
    print(f"Stage summary MD: {output_root / 'stage_summary.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
