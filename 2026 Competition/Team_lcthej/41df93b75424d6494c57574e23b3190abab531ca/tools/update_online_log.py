#!/usr/bin/env python3
"""Maintain the online submission calibration log without network access."""

from __future__ import annotations

import argparse
import csv
import datetime as _dt
import sys
from pathlib import Path
from typing import Any, Iterable

FIELDS = [
    "date_utc",
    "submission_id",
    "branch",
    "git_sha",
    "candidate",
    "enabled_modules",
    "local_gate",
    "online_score",
    "instance_id",
    "online_tasks",
    "baseline_or_prev_tasks",
    "ratio",
    "notes",
]


def utc_now() -> str:
    return _dt.datetime.now(_dt.timezone.utc).replace(microsecond=0).isoformat().replace("+00:00", "Z")


def ensure_log(path: Path) -> None:
    if path.exists():
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as handle:
        csv.DictWriter(handle, fieldnames=FIELDS).writeheader()


def read_rows(path: Path) -> list[dict[str, str]]:
    ensure_log(path)
    with path.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
        if reader.fieldnames != FIELDS:
            raise ValueError(f"{path} header mismatch: expected {FIELDS}, found {reader.fieldnames}")
        return rows


def parse_int(value: str, field: str) -> int:
    try:
        parsed = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field} must be an integer, got {value!r}") from exc
    if parsed < 0:
        raise ValueError(f"{field} must be non-negative, got {value!r}")
    return parsed


def ratio_for(online_tasks: int, baseline_or_prev_tasks: int) -> float:
    return float(online_tasks) / float(max(1, baseline_or_prev_tasks))


def validate_rows(rows: Iterable[dict[str, str]]) -> list[str]:
    errors: list[str] = []
    for index, row in enumerate(rows, start=2):
        for field in FIELDS:
            if field not in row:
                errors.append(f"line {index}: missing field {field}")
        if not row.get("date_utc"):
            errors.append(f"line {index}: date_utc is required")
        if not row.get("branch"):
            errors.append(f"line {index}: branch is required")
        if not row.get("git_sha"):
            errors.append(f"line {index}: git_sha is required")
        if not row.get("candidate"):
            errors.append(f"line {index}: candidate is required")
        if not row.get("local_gate"):
            errors.append(f"line {index}: local_gate is required")
        if not row.get("instance_id"):
            errors.append(f"line {index}: instance_id is required")
        try:
            online_tasks = parse_int(row.get("online_tasks", ""), "online_tasks")
            baseline_tasks = parse_int(row.get("baseline_or_prev_tasks", ""), "baseline_or_prev_tasks")
            expected = ratio_for(online_tasks, baseline_tasks)
            recorded = float(row.get("ratio", ""))
            if abs(recorded - expected) > 1e-6:
                errors.append(f"line {index}: ratio {recorded} does not match {expected:.6f}")
        except ValueError as exc:
            errors.append(f"line {index}: {exc}")
    return errors


def add_row(args: argparse.Namespace) -> int:
    path: Path = args.log
    ensure_log(path)
    rows = read_rows(path)
    online_tasks = parse_int(args.online_tasks, "online_tasks")
    baseline_tasks = parse_int(args.baseline_or_prev_tasks, "baseline_or_prev_tasks")
    row = {
        "date_utc": args.date_utc or utc_now(),
        "submission_id": args.submission_id or "",
        "branch": args.branch,
        "git_sha": args.git_sha,
        "candidate": args.candidate,
        "enabled_modules": args.enabled_modules,
        "local_gate": args.local_gate,
        "online_score": args.online_score,
        "instance_id": args.instance_id,
        "online_tasks": str(online_tasks),
        "baseline_or_prev_tasks": str(baseline_tasks),
        "ratio": f"{ratio_for(online_tasks, baseline_tasks):.6f}",
        "notes": args.notes or "",
    }
    rows.append(row)
    errors = validate_rows(rows)
    if errors:
        for error in errors:
            print(f"ERROR: {error}", file=sys.stderr)
        return 2
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    print(path)
    return 0


def validate_log(args: argparse.Namespace) -> int:
    try:
        rows = read_rows(args.log)
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    errors = validate_rows(rows)
    if errors:
        for error in errors:
            print(f"ERROR: {error}", file=sys.stderr)
        return 1
    print(f"OK: {args.log} ({len(rows)} rows)")
    return 0


def list_rows(args: argparse.Namespace) -> int:
    try:
        rows = read_rows(args.log)
    except ValueError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    limit = args.limit if args.limit is not None else len(rows)
    for row in rows[-limit:]:
        print(
            "{date_utc} {branch} {git_sha} {candidate} {instance_id} tasks={online_tasks} ratio={ratio} gate={local_gate}".format(
                **row
            )
        )
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Validate and update experiments/online_results.csv.")
    parser.add_argument("--log", type=Path, default=Path("experiments/online_results.csv"), help="Online results CSV path")
    sub = parser.add_subparsers(dest="command", required=True)

    validate = sub.add_parser("validate", help="Validate the online log schema and ratios")
    validate.set_defaults(func=validate_log)

    list_cmd = sub.add_parser("list", help="Print recent online rows")
    list_cmd.add_argument("--limit", type=int, help="Number of most recent rows to print")
    list_cmd.set_defaults(func=list_rows)

    add = sub.add_parser("add", help="Append one per-instance online result row")
    add.add_argument("--date-utc", help="UTC timestamp; defaults to now")
    add.add_argument("--submission-id", help="Optional submission/evaluation identifier")
    add.add_argument("--branch", required=True)
    add.add_argument("--git-sha", required=True)
    add.add_argument("--candidate", required=True)
    add.add_argument("--enabled-modules", required=True, help="Comma-separated enabled modules for this submission")
    add.add_argument("--local-gate", required=True, choices=["PASS_SUBMIT_CANDIDATE", "PASS_SUBMIT_PARITY_ONLY", "NO_SUBMIT"], help="Local pre-submit decision")
    add.add_argument("--online-score", required=True, help="Overall online score shown by the evaluator, or N/A")
    add.add_argument("--instance-id", required=True)
    add.add_argument("--online-tasks", required=True)
    add.add_argument("--baseline-or-prev-tasks", required=True)
    add.add_argument("--notes", default="")
    add.set_defaults(func=add_row)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
