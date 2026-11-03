#!/usr/bin/env python3
"""Compare two benchmark output roots case-by-case and by stage."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import Any


STAGES = ("early", "mid", "late")
CLEAN_DEFAULT_METRIC_PREFIXES = (
    "guidedRelax",
    "externalFacade",
    "hugeBoundedPlanner",
    "assignmentCongestionScheduler",
    "regionLimitedCandidateScheduler",
)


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


def load_json(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def load_stage_rows(root: Path) -> dict[str, dict[str, str]]:
    path = root / "stage_summary.csv"
    if not path.exists():
        return {}
    with path.open("r", encoding="utf-8", newline="") as fh:
        return {
            row["case_id"]: row
            for row in csv.DictReader(fh)
            if row.get("case_id")
        }


def as_float(value: Any, default: float = 0.0) -> float:
    if value is None or value == "":
        return default
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def as_int(value: Any, default: int = 0) -> int:
    return int(round(as_float(value, float(default))))


def metric(meta: dict[str, Any], name: str, default: Any = None) -> Any:
    if name in meta:
        return meta[name]
    metrics = meta.get("metrics")
    if isinstance(metrics, dict) and name in metrics:
        return metrics[name]
    return default


def is_positive_number(value: Any) -> bool:
    if isinstance(value, bool):
        return False
    if isinstance(value, (int, float)):
        return value > 0
    return False


def clean_default_metric_allowed(case: dict[str, str], key: str) -> bool:
    case_id = case.get("case_id", "").lower()
    input_file = case.get("input_file", "").lower()
    iron_case = case_id == "iron" or "iron_harvest" in input_file
    if iron_case and key.startswith("hugeBoundedPlanner"):
        return True
    random_400_case = case_id == "rand" or "random-example_400" in input_file
    return random_400_case and key.startswith(
        (
            "guidedRelax",
            "assignmentCongestionScheduler",
            "regionLimitedCandidateScheduler",
        )
    )


def clean_default_failures(cases_file: Path, root: Path) -> list[str]:
    failures: list[str] = []
    for case in read_cases(cases_file):
        case_id = case["case_id"]
        meta_path = root / "meta" / f"{case_id}.meta.json"
        meta = load_json(meta_path)
        if not meta:
            failures.append(f"{case_id}: missing meta file {meta_path}")
            continue
        if meta.get("status") != "ok":
            failures.append(
                f"{case_id}: status is {meta.get('status')!r}, expected 'ok'"
            )
        if meta.get("benchmark_mode") != "clean_default":
            failures.append(
                f"{case_id}: benchmark_mode is "
                f"{meta.get('benchmark_mode')!r}, expected 'clean_default'"
            )
        if meta.get("clean_default_env_scrubbed") is not True:
            failures.append(f"{case_id}: clean_default_env_scrubbed is not true")

        active_lorr_env = meta.get("active_lorr_env") or {}
        unexpected_env = sorted(
            name
            for name in active_lorr_env
            if name != "LORR_ENTRY_TIMING_STDOUT"
        )
        if unexpected_env:
            failures.append(
                f"{case_id}: unexpected child LORR env after scrub: "
                + ", ".join(unexpected_env)
            )

        metrics = meta.get("metrics", {})
        for key, value in sorted(metrics.items()):
            if key.startswith(CLEAN_DEFAULT_METRIC_PREFIXES) and is_positive_number(
                value
            ):
                if clean_default_metric_allowed(case, key):
                    continue
                failures.append(f"{case_id}: {key}={value}, expected 0")
    return failures


def pct_delta(current: int, baseline: int) -> str:
    if baseline == 0:
        if current == 0:
            return "0.0"
        return "inf"
    return f"{(current - baseline) * 100.0 / baseline:.3f}"


def fmt(value: Any, digits: int = 3) -> str:
    if value is None:
        return ""
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return str(value)


def build_rows(
    cases_file: Path,
    baseline_root: Path,
    current_root: Path,
) -> list[dict[str, Any]]:
    baseline_stages = load_stage_rows(baseline_root)
    current_stages = load_stage_rows(current_root)
    rows: list[dict[str, Any]] = []
    for case in read_cases(cases_file):
        case_id = case["case_id"]
        baseline_meta = load_json(baseline_root / "meta" / f"{case_id}.meta.json")
        current_meta = load_json(current_root / "meta" / f"{case_id}.meta.json")
        baseline_stage = baseline_stages.get(case_id, {})
        current_stage = current_stages.get(case_id, {})

        baseline_finished = as_int(metric(baseline_meta, "numTaskFinished"))
        current_finished = as_int(metric(current_meta, "numTaskFinished"))
        row: dict[str, Any] = {
            "case_id": case_id,
            "simulation_time": case["simulation_time"],
            "baseline_status": baseline_meta.get("status", "missing"),
            "current_status": current_meta.get("status", "missing"),
            "baseline_finished": baseline_finished,
            "current_finished": current_finished,
            "delta_finished": current_finished - baseline_finished,
            "pct_delta_finished": pct_delta(current_finished, baseline_finished),
            "baseline_entry_timeouts": as_int(metric(baseline_meta, "numEntryTimeouts")),
            "current_entry_timeouts": as_int(metric(current_meta, "numEntryTimeouts")),
            "baseline_planner_mean": as_float(metric(baseline_meta, "plannerTimeMeanSec")),
            "current_planner_mean": as_float(metric(current_meta, "plannerTimeMeanSec")),
            "baseline_wall_sec": as_float(baseline_meta.get("wall_sec")),
            "current_wall_sec": as_float(current_meta.get("wall_sec")),
        }
        row["delta_entry_timeouts"] = (
            row["current_entry_timeouts"] - row["baseline_entry_timeouts"]
        )
        row["delta_planner_mean"] = (
            row["current_planner_mean"] - row["baseline_planner_mean"]
        )
        for stage in STAGES:
            base_value = as_int(baseline_stage.get(f"{stage}Finished"))
            current_value = as_int(current_stage.get(f"{stage}Finished"))
            row[f"baseline_{stage}"] = base_value
            row[f"current_{stage}"] = current_value
            row[f"delta_{stage}"] = current_value - base_value
        rows.append(row)
    return rows


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    fieldnames = [
        "case_id",
        "simulation_time",
        "baseline_status",
        "current_status",
        "baseline_finished",
        "current_finished",
        "delta_finished",
        "pct_delta_finished",
        "baseline_early",
        "current_early",
        "delta_early",
        "baseline_mid",
        "current_mid",
        "delta_mid",
        "baseline_late",
        "current_late",
        "delta_late",
        "baseline_entry_timeouts",
        "current_entry_timeouts",
        "delta_entry_timeouts",
        "baseline_planner_mean",
        "current_planner_mean",
        "delta_planner_mean",
        "baseline_wall_sec",
        "current_wall_sec",
    ]
    with path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key) for key in fieldnames})


def write_markdown(
    path: Path,
    rows: list[dict[str, Any]],
    baseline_root: Path,
    current_root: Path,
) -> None:
    total_baseline = sum(as_int(row["baseline_finished"]) for row in rows)
    total_current = sum(as_int(row["current_finished"]) for row in rows)
    sorted_by_delta = sorted(rows, key=lambda row: as_int(row["delta_finished"]))
    biggest_regressions = [row for row in sorted_by_delta if as_int(row["delta_finished"]) < 0][:3]
    biggest_gains = [
        row
        for row in sorted(rows, key=lambda row: as_int(row["delta_finished"]), reverse=True)
        if as_int(row["delta_finished"]) > 0
    ][:3]

    lines = [
        "# Benchmark Run Comparison",
        "",
        f"- Baseline root: `{baseline_root}`",
        f"- Current root: `{current_root}`",
        f"- Total finished: {total_current} vs {total_baseline} (`{total_current - total_baseline:+d}`)",
        "",
        "| Case | Base | Current | Delta | Delta % | Early Delta | Mid Delta | Late Delta | Entry Timeout Delta | Planner Mean Delta |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for row in rows:
        lines.append(
            "| {case} | {base} | {cur} | {delta:+d} | {pct} | {early:+d} | {mid:+d} | {late:+d} | {timeout:+d} | {planner:+.3f} |".format(
                case=row["case_id"],
                base=as_int(row["baseline_finished"]),
                cur=as_int(row["current_finished"]),
                delta=as_int(row["delta_finished"]),
                pct=row["pct_delta_finished"],
                early=as_int(row["delta_early"]),
                mid=as_int(row["delta_mid"]),
                late=as_int(row["delta_late"]),
                timeout=as_int(row["delta_entry_timeouts"]),
                planner=as_float(row["delta_planner_mean"]),
            )
        )
    lines.extend(["", "## Biggest Regressions", ""])
    if biggest_regressions:
        for row in biggest_regressions:
            lines.append(
                f"- `{row['case_id']}`: {as_int(row['delta_finished']):+d} tasks"
            )
    else:
        lines.append("- None")
    lines.extend(["", "## Biggest Gains", ""])
    if biggest_gains:
        for row in biggest_gains:
            lines.append(
                f"- `{row['case_id']}`: {as_int(row['delta_finished']):+d} tasks"
            )
    else:
        lines.append("- None")
    lines.append("")
    path.write_text("\n".join(lines), encoding="utf-8")


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        description="Compare two benchmark output roots case-by-case and by stage."
    )
    parser.add_argument("cases_file", type=Path)
    parser.add_argument("baseline_root", type=Path)
    parser.add_argument("current_root", type=Path)
    parser.add_argument("output_root", type=Path)
    parser.add_argument(
        "--require-clean-default-baseline",
        action="store_true",
        help="fail unless the baseline root was produced by the clean-default benchmark path",
    )
    args = parser.parse_args(argv[1:])

    cases_file = args.cases_file
    baseline_root = args.baseline_root
    current_root = args.current_root
    output_root = args.output_root
    output_root.mkdir(parents=True, exist_ok=True)

    if args.require_clean_default_baseline:
        failures = clean_default_failures(cases_file, baseline_root)
        if failures:
            print("baseline clean-default check failed:", file=sys.stderr)
            for failure in failures:
                print(f"  - {failure}", file=sys.stderr)
            return 1

    rows = build_rows(cases_file, baseline_root, current_root)
    write_csv(output_root / "comparison.csv", rows)
    write_markdown(output_root / "comparison.md", rows, baseline_root, current_root)
    print(f"Comparison CSV: {output_root / 'comparison.csv'}")
    print(f"Comparison MD: {output_root / 'comparison.md'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
