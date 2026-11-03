#!/usr/bin/env python3
"""Check official per-instance results against historical hard gates."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any


DEFAULT_GATES = Path("config/official_instance_gates.json")


def load_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def metric_from_score_detail(value: Any) -> int | None:
    if isinstance(value, dict):
        metric = value.get("my_metric")
        if metric is None:
            metric = value.get("tasks")
        if metric is None:
            return None
        return int(metric)
    if isinstance(value, (int, float)):
        return int(value)
    return None


def metrics_from_score_details(score_details: Any) -> dict[str, int]:
    if not isinstance(score_details, dict):
        return {}
    metrics: dict[str, int] = {}
    for instance, value in score_details.items():
        metric = metric_from_score_detail(value)
        if metric is not None:
            metrics[str(instance)] = metric
    return metrics


def latest_submission(submissions: list[dict[str, Any]]) -> dict[str, Any] | None:
    if not submissions:
        return None
    return max(submissions, key=lambda item: str(item.get("date", "")))


def find_submission(
    payload: dict[str, Any],
    team_name: str,
    submission_date: str | None,
) -> dict[str, Any] | None:
    leader_board = payload.get("leader_board")
    if not isinstance(leader_board, dict):
        return None

    for group in leader_board.get("all_submissions", []) or []:
        if not isinstance(group, dict):
            continue
        group_team = str(group.get("team_name") or group.get("name") or "")
        group_repo = str(group.get("name") or "")
        if group_team != team_name and group_repo != team_name:
            continue
        submissions = [
            item for item in group.get("submissions", []) if isinstance(item, dict)
        ]
        if submission_date:
            for item in submissions:
                if str(item.get("date")) == submission_date:
                    return item
            return None
        return latest_submission(submissions)

    for section in ("All", "Combined", "Scheduler", "Execution"):
        for row in leader_board.get(section, []) or []:
            if not isinstance(row, dict):
                continue
            info = row.get("team_info") if isinstance(row.get("team_info"), dict) else {}
            row_team = str(info.get("team_name") or row.get("team_name") or row.get("name") or "")
            if row_team != team_name:
                continue
            if submission_date and str(row.get("sub_date") or row.get("date")) != submission_date:
                continue
            return row
    return None


def extract_candidate_metrics(
    payload: dict[str, Any],
    team_name: str,
    submission_date: str | None,
) -> tuple[dict[str, int], str]:
    if "score_details" in payload:
        return metrics_from_score_details(payload.get("score_details")), "score_details"

    submission = find_submission(payload, team_name, submission_date)
    if submission is not None:
        label = str(submission.get("date") or submission.get("sub_date") or "submission")
        return metrics_from_score_details(submission.get("score_details")), label

    if isinstance(payload.get("instances"), dict):
        metrics: dict[str, int] = {}
        for instance, value in payload["instances"].items():
            if isinstance(value, dict):
                metric = value.get("tasks")
                if metric is None:
                    metric = value.get("my_metric")
                if metric is None:
                    continue
                metrics[str(instance)] = int(metric)
            elif isinstance(value, (int, float)):
                metrics[str(instance)] = int(value)
        if metrics:
            return metrics, "instances"

    flat_metrics: dict[str, int] = {}
    for instance, value in payload.items():
        if isinstance(value, (int, float)):
            flat_metrics[str(instance)] = int(value)
    return flat_metrics, "flat"


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Validate official task counts against S1mple historical per-instance "
            "hard gates. Promotion mode requires strictly exceeding history best."
        )
    )
    parser.add_argument("candidate_json", type=Path)
    parser.add_argument("--gates", type=Path, default=DEFAULT_GATES)
    parser.add_argument("--team", default=None)
    parser.add_argument("--submission-date", default=None)
    parser.add_argument(
        "--mode",
        choices=("restore", "promote"),
        default="promote",
        help="restore allows equality with history best; promote requires +1 task",
    )
    parser.add_argument(
        "--instance",
        action="append",
        default=[],
        help="instance to check; default checks every instance in the gate file",
    )
    parser.add_argument(
        "--allow-missing",
        action="store_true",
        help="do not fail when a requested instance is absent from the candidate",
    )
    args = parser.parse_args(argv[1:])

    gates = load_json(args.gates)
    team_name = args.team or str(gates.get("team_name") or "")
    gate_instances = gates.get("instances")
    if not isinstance(gate_instances, dict):
        raise SystemExit(f"bad gate file: {args.gates}")

    candidate = load_json(args.candidate_json)
    metrics, source_label = extract_candidate_metrics(
        candidate,
        team_name,
        args.submission_date,
    )

    selected = args.instance or sorted(gate_instances)
    failures = 0
    print(f"candidate={args.candidate_json}")
    print(f"source={source_label}")
    print(f"mode={args.mode}")
    print("| instance | candidate | required | delta | decision |")
    print("|---|---:|---:|---:|---|")
    for instance in selected:
        gate = gate_instances.get(instance)
        if not isinstance(gate, dict):
            print(f"| `{instance}` | n/a | n/a | n/a | missing_gate |")
            failures += 1
            continue
        required = int(
            gate["history_best_tasks"]
            if args.mode == "restore"
            else gate["promotion_min_tasks"]
        )
        value = metrics.get(instance)
        if value is None:
            print(f"| `{instance}` | n/a | {required} | n/a | missing_candidate |")
            if not args.allow_missing:
                failures += 1
            continue
        delta = value - required
        decision = "pass" if value >= required else "fail"
        if decision == "fail":
            failures += 1
        print(f"| `{instance}` | {value} | {required} | {delta:+d} | {decision} |")

    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
