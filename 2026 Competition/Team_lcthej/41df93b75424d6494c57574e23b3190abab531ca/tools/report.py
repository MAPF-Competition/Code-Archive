#!/usr/bin/env python3
"""Render a concise markdown summary for a LoRR experiment directory."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any

from experiment_common import fmt_float, read_csv_rows, read_json, to_float


def load_optional_json(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {}
    try:
        data = read_json(path)
    except Exception:  # noqa: BLE001 - reports should keep going with partial data.
        return {"_error": f"could not read {path}"}
    return data if isinstance(data, dict) else {"_value": data}


def discover_metrics_files(run_dir: Path) -> list[Path]:
    candidates = []
    for pattern in ("*.metrics.jsonl", "*metrics*.jsonl", "per_case/*metrics*.jsonl", "per_case/*.metrics.jsonl"):
        candidates.extend(run_dir.glob(pattern))
    return sorted({path for path in candidates if path.is_file()})


def summarize_metrics(run_dir: Path) -> dict[str, Any]:
    files = discover_metrics_files(run_dir)
    summary: dict[str, Any] = {
        "status": "N/A" if not files else "available",
        "files": [str(path) for path in files],
        "line_count": 0,
        "components": {},
        "latest_completed_tasks": None,
        "latest_staged_action_empty_agents": None,
        "latest_staged_action_empty_rate": None,
        "latest_staged_action_mean_length": None,
        "latest_stop_rate": None,
    }
    for path in files:
        try:
            handle = path.open("r", encoding="utf-8")
        except OSError:
            continue
        with handle:
            for line in handle:
                line = line.strip()
                if not line:
                    continue
                try:
                    item = json.loads(line)
                except json.JSONDecodeError:
                    continue
                summary["line_count"] += 1
                component = str(item.get("component") or "unknown")
                comp = summary["components"].setdefault(component, {"count": 0, "events": {}})
                comp["count"] += 1
                event = str(item.get("event") or "unknown")
                comp["events"][event] = comp["events"].get(event, 0) + 1
                for src, dest in (
                    ("completed_tasks", "latest_completed_tasks"),
                    ("staged_action_empty_agents", "latest_staged_action_empty_agents"),
                    ("staged_action_empty_rate", "latest_staged_action_empty_rate"),
                    ("staged_action_mean_length", "latest_staged_action_mean_length"),
                    ("stop_rate", "latest_stop_rate"),
                ):
                    if src in item:
                        summary[dest] = item[src]
    return summary


def render_run_report(run_dir: Path) -> str:
    metadata = load_optional_json(run_dir / "metadata.json")
    paired = load_optional_json(run_dir / "paired_summary.json")
    gate = load_optional_json(run_dir / "gate_summary.json")
    metrics = summarize_metrics(run_dir)
    cases_path = run_dir / "cases.csv"
    rows = read_csv_rows(cases_path) if cases_path.exists() else []

    lines = [
        "# Experiment Report",
        "",
        f"Run directory: `{run_dir}`",
        "",
        "## Metadata",
        f"- Candidate: {metadata.get('candidate', 'unavailable')}",
        f"- Git SHA: {metadata.get('git_sha', 'unavailable')}",
        f"- Branch: {metadata.get('branch', 'unavailable')}",
        f"- Baseline SHA: {metadata.get('baseline_sha', 'unavailable')}",
        f"- Build type: {metadata.get('build_type', 'unavailable')}",
        f"- CMake flags: {metadata.get('cmake_flags', 'unavailable')}",
        f"- Start-Kit version: {metadata.get('start_kit_version', 'unavailable')}",
        f"- Date UTC: {metadata.get('date_utc', 'unavailable')}",
        f"- Host: {metadata.get('host', 'unavailable')}",
        "",
        "## Paired statistics",
        f"- Cases: {paired.get('case_count', len(rows))}",
        f"- Valid pairs: {paired.get('valid_pair_count', 'unavailable')}",
        f"- Mean ratio: {fmt_float(to_float(paired.get('mean_ratio'))) or 'unavailable'}",
        f"- Median ratio: {fmt_float(to_float(paired.get('median_ratio'))) or 'unavailable'}",
        f"- CVaR10 ratio: {fmt_float(to_float(paired.get('cvar10_ratio'))) or 'unavailable'}",
        f"- Runtime p95 ratio: {fmt_float(to_float(paired.get('runtime_p95_ratio'))) or 'unavailable'}",
        "",
        "## Gate",
    ]
    if gate:
        lines.append(f"- Submission decision: {gate.get('submission_status', 'NO_SUBMIT')}")
        lines.append(f"- Hard gate result: {'PASS' if gate.get('pass') else 'FAIL'}")
        failures = gate.get("failures") or []
        if failures:
            for failure in failures:
                lines.append(f"- Failure: {failure}")
        else:
            lines.append("- No hard-fail details recorded.")
    else:
        lines.append("- Gate has not been run for this experiment directory.")

    residual = gate.get("residual_adjustment") if isinstance(gate, dict) else None
    if residual:
        lines.extend([
            "",
            "## Residual calibration",
            f"- Status: {residual.get('status', 'N/A')}",
            f"- Adjusted mean ratio: {fmt_float(to_float(residual.get('adjusted_mean_ratio'))) or 'unavailable'}",
            f"- Adjusted median ratio: {fmt_float(to_float(residual.get('adjusted_median_ratio'))) or 'unavailable'}",
            f"- Adjusted CVaR10 ratio: {fmt_float(to_float(residual.get('adjusted_cvar10_ratio'))) or 'unavailable'}",
        ])

    lines.extend([
        "",
        "## Metrics",
        f"- Status: {metrics.get('status', 'N/A')}",
        f"- Files: {len(metrics.get('files', []))}",
        f"- JSONL lines: {metrics.get('line_count', 0)}",
        f"- Latest completed tasks: {metrics.get('latest_completed_tasks', 'unavailable')}",
        f"- Latest staged-action empty agents: {metrics.get('latest_staged_action_empty_agents', 'unavailable')}",
        f"- Latest staged-action empty rate: {metrics.get('latest_staged_action_empty_rate', 'unavailable')}",
        f"- Latest staged-action mean length: {metrics.get('latest_staged_action_mean_length', 'unavailable')}",
        f"- Latest STOP rate: {metrics.get('latest_stop_rate', 'unavailable')}",
    ])
    if metrics.get("components"):
        lines.extend(["", "### Metric components", "", "| Component | Count | Events |", "|---|---:|---|"])
        for component, data in sorted(metrics["components"].items()):
            events = ", ".join(f"{k}:{v}" for k, v in sorted((data.get("events") or {}).items()))
            lines.append(f"| {component} | {data.get('count', 0)} | {events} |")
    else:
        lines.append("- Mechanism metrics are omitted because no metrics JSONL files were found. Enable `LORR_METRICS_ENABLE=1` and set `LORR_METRICS_PATH` during a run to collect them.")

    if rows:
        lines.extend(["", "## Cases", "", "| Case | Domain | Base | Candidate | Ratio | Runtime ratio |", "|---|---|---:|---:|---:|---:|"])
        for row in rows:
            lines.append(
                "| {case} | {domain} | {base} | {cand} | {ratio} | {runtime} |".format(
                    case=row.get("case_id", ""),
                    domain=row.get("domain", ""),
                    base=row.get("baseline_tasks", ""),
                    cand=row.get("candidate_tasks", ""),
                    ratio=row.get("ratio", ""),
                    runtime=row.get("runtime_ratio", ""),
                )
            )
    lines.append("")
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Summarize a LoRR experiment output directory.")
    parser.add_argument("--run-dir", type=Path, required=True, help="Experiment output directory")
    parser.add_argument("--output", type=Path, help="Optional markdown output path")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    report = render_run_report(args.run_dir)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(report, encoding="utf-8")
    print(report)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
