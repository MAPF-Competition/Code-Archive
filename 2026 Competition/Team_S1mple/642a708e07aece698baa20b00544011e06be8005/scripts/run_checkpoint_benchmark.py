#!/usr/bin/env python3
"""Run benchmark cases by checkpoints and stop weak experiments early."""

from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
import subprocess
import sys
import tarfile
from pathlib import Path
from typing import Any


DEFAULT_CHECKPOINTS = "500,1000,1500,2000,2500,3000,3500,4000,4500,5000"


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


def parse_checkpoints(raw: str) -> list[int]:
    checkpoints: set[int] = set()
    for part in raw.split(","):
        value = part.strip()
        if not value:
            continue
        checkpoint = int(value)
        if checkpoint <= 0:
            raise ValueError(f"checkpoint must be positive: {checkpoint}")
        checkpoints.add(checkpoint)
    if not checkpoints:
        raise ValueError("at least one checkpoint is required")
    return sorted(checkpoints)


def load_json(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def load_baseline_payload(baseline_root: Path, case_id: str) -> dict[str, Any]:
    direct_json = baseline_root / "json" / f"{case_id}.json"
    if direct_json.exists():
        return load_json(direct_json)

    archive_path = baseline_root / "json_outputs.tar.gz"
    if archive_path.exists():
        member_names = (
            f"json/{case_id}.json",
            f"./json/{case_id}.json",
            f"{case_id}.json",
        )
        with tarfile.open(archive_path, "r:gz") as archive:
            for member_name in member_names:
                try:
                    member = archive.getmember(member_name)
                except KeyError:
                    continue
                extracted = archive.extractfile(member)
                if extracted is None:
                    continue
                return json.load(extracted)
        raise FileNotFoundError(
            f"{archive_path} does not contain json/{case_id}.json"
        )

    raise FileNotFoundError(
        f"missing baseline JSON for {case_id}: expected {direct_json} "
        f"or {archive_path}"
    )


def completed_tasks_by_timestep(payload: dict[str, Any], timestep_limit: int) -> int:
    tasks = payload.get("tasks") or []
    events = payload.get("events") or []

    task_errand_count: dict[int, int] = {}
    for task in tasks:
        if not isinstance(task, list) or len(task) < 3:
            continue
        task_id = int(task[0])
        task_errand_count[task_id] = len(task[2]) // 2

    completed_tasks: set[int] = set()
    for event in events:
        if not isinstance(event, list) or len(event) < 4:
            continue
        timestep = int(event[0])
        if timestep > timestep_limit:
            continue
        task_id = int(event[2])
        sequence_id = int(event[3])
        if task_id in completed_tasks:
            continue
        if task_errand_count.get(task_id) != sequence_id:
            continue
        completed_tasks.add(task_id)
    return len(completed_tasks)


def as_float(value: Any, default: float = 0.0) -> float:
    if value is None or value == "":
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def as_int(value: Any, default: int = 0) -> int:
    return int(round(as_float(value, float(default))))


def pct_delta(current: int, baseline: int) -> str:
    if baseline == 0:
        if current == 0:
            return "0.000"
        return "inf"
    return f"{(current - baseline) * 100.0 / baseline:.3f}"


def significant_threshold(
    baseline_finished: int,
    min_delta_tasks: int,
    min_delta_pct: float,
) -> int:
    pct_threshold = math.ceil(baseline_finished * min_delta_pct / 100.0)
    return max(min_delta_tasks, pct_threshold)


def current_case_metrics(output_root: Path, case_id: str) -> tuple[dict[str, Any], dict[str, Any]]:
    payload = load_json(output_root / "json" / f"{case_id}.json")
    meta = load_json(output_root / "meta" / f"{case_id}.meta.json")
    return payload, meta


def case_metric(payload: dict[str, Any], meta: dict[str, Any], key: str) -> Any:
    metrics = meta.get("metrics")
    if not isinstance(metrics, dict):
        metrics = {}
    for source in (metrics, meta, payload):
        value = source.get(key)
        if value is not None:
            return value
    return None


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    fieldnames = [
        "case_id",
        "input_file",
        "checkpoint",
        "baseline_finished",
        "current_finished",
        "delta_finished",
        "pct_delta_finished",
        "significant_threshold",
        "significant",
        "decision",
        "status",
        "current_entry_timeouts",
        "current_planner_errors",
        "current_schedule_errors",
        "current_wall_sec",
        "current_output_root",
    ]
    with path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({field: row.get(field) for field in fieldnames})


def write_markdown(
    path: Path,
    rows: list[dict[str, Any]],
    baseline_root: Path,
    checkpoints: list[int],
    min_checkpoints_before_stop: int,
    min_delta_tasks: int,
    min_delta_pct: float,
) -> None:
    lines = [
        "# Checkpoint Benchmark Summary",
        "",
        f"- Baseline root: `{baseline_root}`",
        f"- Checkpoints: `{','.join(str(value) for value in checkpoints)}`",
        (
            "- Significant gain threshold: "
            f"`max({min_delta_tasks} tasks, {min_delta_pct:.3f}% of baseline checkpoint finished)`"
        ),
        (
            "- Early stop rule: stop a case after "
            f"`{min_checkpoints_before_stop}` checkpoints if none reached the threshold."
        ),
        "",
        "| Case | Tick | Base | Current | Delta | Delta % | Threshold | Significant | Decision | Status | Entry TO | Wall(s) |",
        "|---|---:|---:|---:|---:|---:|---:|---|---|---|---:|---:|",
    ]
    for row in rows:
        lines.append(
            "| {case} | {tick} | {base} | {cur} | {delta:+d} | {pct} | {threshold} | {sig} | {decision} | {status} | {entry} | {wall:.2f} |".format(
                case=row.get("case_id", ""),
                tick=as_int(row.get("checkpoint")),
                base=as_int(row.get("baseline_finished")),
                cur=as_int(row.get("current_finished")),
                delta=as_int(row.get("delta_finished")),
                pct=row.get("pct_delta_finished", ""),
                threshold=as_int(row.get("significant_threshold")),
                sig="yes" if row.get("significant") else "no",
                decision=row.get("decision", ""),
                status=row.get("status", ""),
                entry=as_int(row.get("current_entry_timeouts")),
                wall=as_float(row.get("current_wall_sec")),
            )
        )
    lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


def write_outputs(
    output_root: Path,
    rows: list[dict[str, Any]],
    baseline_root: Path,
    checkpoints: list[int],
    min_checkpoints_before_stop: int,
    min_delta_tasks: int,
    min_delta_pct: float,
) -> None:
    write_csv(output_root / "checkpoint_summary.csv", rows)
    write_markdown(
        output_root / "checkpoint_summary.md",
        rows,
        baseline_root,
        checkpoints,
        min_checkpoints_before_stop,
        min_delta_tasks,
        min_delta_pct,
    )


def run_benchmark_case(
    repo_root: Path,
    case_id: str,
    input_file: str,
    checkpoint: int,
    output_root: Path,
) -> int:
    command = [
        "./scripts/run_benchmark_case.sh",
        case_id,
        input_file,
        str(checkpoint),
        str(output_root),
    ]
    completed = subprocess.run(command, cwd=repo_root, check=False)
    return completed.returncode


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Run benchmark cases at intermediate tick checkpoints and stop "
            "cases that do not beat the baseline early."
        )
    )
    parser.add_argument("cases_file", type=Path)
    parser.add_argument("baseline_root", type=Path)
    parser.add_argument("output_root", type=Path)
    parser.add_argument(
        "--checkpoints",
        default=DEFAULT_CHECKPOINTS,
        help=f"comma-separated checkpoint ticks; default: {DEFAULT_CHECKPOINTS}",
    )
    parser.add_argument(
        "--min-checkpoints-before-stop",
        type=int,
        default=2,
        help="number of checkpoints to run before a no-gain early stop is allowed",
    )
    parser.add_argument(
        "--min-delta-tasks",
        type=int,
        default=3,
        help="minimum absolute task gain required to count as significant",
    )
    parser.add_argument(
        "--min-delta-pct",
        type=float,
        default=1.0,
        help="minimum percentage task gain over baseline required to count as significant",
    )
    parser.add_argument(
        "--case",
        dest="case_ids",
        action="append",
        default=[],
        help="case id to run; can be passed more than once",
    )
    parser.add_argument(
        "--skip-existing",
        action="store_true",
        help="reuse an existing checkpoint output JSON instead of rerunning it",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="print selected cases/checkpoints without running benchmarks",
    )
    args = parser.parse_args(argv[1:])

    if args.min_checkpoints_before_stop <= 0:
        parser.error("--min-checkpoints-before-stop must be positive")
    if args.min_delta_tasks < 0:
        parser.error("--min-delta-tasks must be non-negative")
    if args.min_delta_pct < 0:
        parser.error("--min-delta-pct must be non-negative")

    repo_root = Path(__file__).resolve().parents[1]
    cases_file = args.cases_file
    baseline_root = args.baseline_root
    output_root = args.output_root
    checkpoints = parse_checkpoints(args.checkpoints)
    selected_case_ids = set(args.case_ids)

    cases = read_cases(cases_file)
    if selected_case_ids:
        cases = [case for case in cases if case["case_id"] in selected_case_ids]
    if not cases:
        parser.error("no matching benchmark cases")

    if args.dry_run:
        for case in cases:
            max_tick = int(case["simulation_time"])
            case_checkpoints = [tick for tick in checkpoints if tick <= max_tick]
            if max_tick not in case_checkpoints:
                case_checkpoints.append(max_tick)
            print(f"{case['case_id']}: {','.join(str(tick) for tick in case_checkpoints)}")
        return 0

    output_root.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(cases_file, output_root / "cases.tsv")
    policy = {
        "baseline_root": str(baseline_root),
        "checkpoints": checkpoints,
        "min_checkpoints_before_stop": args.min_checkpoints_before_stop,
        "min_delta_tasks": args.min_delta_tasks,
        "min_delta_pct": args.min_delta_pct,
    }
    (output_root / "checkpoint_policy.json").write_text(
        json.dumps(policy, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )

    rows: list[dict[str, Any]] = []
    exit_code = 0
    baseline_payloads: dict[str, dict[str, Any]] = {}

    for case in cases:
        case_id = case["case_id"]
        input_file = case["input_file"]
        max_tick = int(case["simulation_time"])
        case_checkpoints = [tick for tick in checkpoints if tick <= max_tick]
        if max_tick not in case_checkpoints:
            case_checkpoints.append(max_tick)
        case_checkpoints = sorted(set(case_checkpoints))
        if not case_checkpoints:
            continue

        baseline_payloads[case_id] = load_baseline_payload(baseline_root, case_id)
        saw_significant_gain = False
        stopped_case = False

        for index, checkpoint in enumerate(case_checkpoints, start=1):
            checkpoint_root = output_root / f"t{checkpoint}"
            current_json = checkpoint_root / "json" / f"{case_id}.json"

            if args.skip_existing and current_json.exists():
                case_exit = 0
                print(f"== {case_id} @ {checkpoint}: reusing {current_json} ==")
            else:
                print(f"== {case_id} @ {checkpoint}: checkpoint benchmark ==")
                case_exit = run_benchmark_case(
                    repo_root,
                    case_id,
                    input_file,
                    checkpoint,
                    checkpoint_root,
                )

            payload, meta = current_case_metrics(checkpoint_root, case_id)
            current_finished = as_int(case_metric(payload, meta, "numTaskFinished"))
            baseline_finished = completed_tasks_by_timestep(
                baseline_payloads[case_id],
                checkpoint,
            )
            delta_finished = current_finished - baseline_finished
            threshold = significant_threshold(
                baseline_finished,
                args.min_delta_tasks,
                args.min_delta_pct,
            )
            significant = delta_finished >= threshold
            if significant:
                saw_significant_gain = True

            status = meta.get("status", "missing")
            if case_exit != 0 or status != "ok":
                decision = "stop_case_failed"
                stopped_case = True
                exit_code = 1
            elif checkpoint == max_tick:
                decision = "full_completed"
            elif saw_significant_gain:
                decision = "continue_significant_gain"
            elif index < args.min_checkpoints_before_stop:
                decision = "continue_waiting_for_min_checkpoints"
            else:
                decision = "stop_no_significant_early_gain"
                stopped_case = True

            rows.append(
                {
                    "case_id": case_id,
                    "input_file": input_file,
                    "checkpoint": checkpoint,
                    "baseline_finished": baseline_finished,
                    "current_finished": current_finished,
                    "delta_finished": delta_finished,
                    "pct_delta_finished": pct_delta(
                        current_finished,
                        baseline_finished,
                    ),
                    "significant_threshold": threshold,
                    "significant": significant,
                    "decision": decision,
                    "status": status,
                    "current_entry_timeouts": as_int(
                        case_metric(payload, meta, "numEntryTimeouts")
                    ),
                    "current_planner_errors": as_int(
                        case_metric(payload, meta, "numPlannerErrors")
                    ),
                    "current_schedule_errors": as_int(
                        case_metric(payload, meta, "numScheduleErrors")
                    ),
                    "current_wall_sec": as_float(meta.get("wall_sec")),
                    "current_output_root": str(checkpoint_root),
                }
            )
            write_outputs(
                output_root,
                rows,
                baseline_root,
                checkpoints,
                args.min_checkpoints_before_stop,
                args.min_delta_tasks,
                args.min_delta_pct,
            )

            if stopped_case:
                break

    print(f"Checkpoint summary CSV: {output_root / 'checkpoint_summary.csv'}")
    print(f"Checkpoint summary MD: {output_root / 'checkpoint_summary.md'}")
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
