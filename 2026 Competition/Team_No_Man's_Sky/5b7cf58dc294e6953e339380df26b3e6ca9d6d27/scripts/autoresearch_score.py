#!/usr/bin/env python3

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path


def parse_number(raw: str | None) -> float | None:
    if raw is None:
        return None
    text = raw.strip()
    if not text:
        return None
    try:
        value = float(text)
    except ValueError:
        return None
    if not math.isfinite(value):
        return None
    return value


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def aggregate(path: Path, metric: str) -> dict:
    rows = read_csv(path)
    scenarios: dict[str, float] = {}
    failed_rows = 0
    missing_metric_rows = 0

    for row in rows:
        exit_code = (row.get("exit code") or "").strip()
        if exit_code and exit_code != "0":
            failed_rows += 1
            continue

        value = parse_number(row.get(metric))
        if value is None:
            missing_metric_rows += 1
            continue

        scenario = (row.get("scenario") or "unknown").strip() or "unknown"
        scenarios[scenario] = scenarios.get(scenario, 0.0) + value

    total = sum(scenarios.values())
    return {
        "path": str(path),
        "metric": metric,
        "rows": len(rows),
        "used_rows": len(rows) - failed_rows - missing_metric_rows,
        "failed_rows": failed_rows,
        "missing_metric_rows": missing_metric_rows,
        "total": total,
        "scenarios": scenarios,
    }


def pct_delta(candidate: float, baseline: float) -> float | None:
    if baseline == 0:
        return None
    return 100.0 * (candidate - baseline) / baseline


def signed_regression_pct(delta_pct: float | None, higher_is_better: bool) -> float | None:
    if delta_pct is None:
        return None
    if higher_is_better:
        return delta_pct if delta_pct < 0 else 0.0
    return delta_pct if delta_pct > 0 else 0.0


def improvement_pct(delta_pct: float | None, higher_is_better: bool) -> float | None:
    if delta_pct is None:
        return None
    return delta_pct if higher_is_better else -delta_pct


def compare(baseline: dict, candidate: dict, higher_is_better: bool) -> dict:
    scenario_rows = []
    worst_signed = None
    worst_magnitude = None
    worst_scenario = None
    all_scenarios = sorted(set(baseline["scenarios"]) | set(candidate["scenarios"]))

    for scenario in all_scenarios:
        base_value = baseline["scenarios"].get(scenario, 0.0)
        cand_value = candidate["scenarios"].get(scenario, 0.0)
        delta = cand_value - base_value
        delta_pct = pct_delta(cand_value, base_value)
        regression = signed_regression_pct(delta_pct, higher_is_better)
        regression_magnitude = abs(regression) if regression is not None else None
        scenario_rows.append(
            {
                "scenario": scenario,
                "baseline": base_value,
                "candidate": cand_value,
                "delta": delta,
                "delta_pct": delta_pct,
                "improvement_pct": improvement_pct(delta_pct, higher_is_better),
                "regression_pct": regression,
                "regression_magnitude_pct": regression_magnitude,
            }
        )
        if regression_magnitude is not None and (
            worst_magnitude is None or regression_magnitude > worst_magnitude
        ):
            worst_signed = regression
            worst_magnitude = regression_magnitude
            worst_scenario = scenario

    total_delta_pct = pct_delta(candidate["total"], baseline["total"])
    return {
        "metric": candidate["metric"],
        "higher_is_better": higher_is_better,
        "baseline": baseline,
        "candidate": candidate,
        "delta": candidate["total"] - baseline["total"],
        "delta_pct": total_delta_pct,
        "improvement_pct": improvement_pct(total_delta_pct, higher_is_better),
        "worst_regression_pct": worst_signed,
        "worst_regression_magnitude_pct": worst_magnitude,
        "worst_regression_scenario": worst_scenario,
        "scenarios": scenario_rows,
    }


def decide(
    summary: dict,
    acceptance_threshold_pct: float,
    regression_guard_pct: float | None,
) -> dict:
    candidate = summary["candidate"]
    if candidate["used_rows"] == 0:
        return {
            "decision": "crash",
            "reason": "candidate has no usable metric rows",
        }
    if candidate["failed_rows"] > 0:
        return {
            "decision": "inconclusive",
            "reason": f"candidate has {candidate['failed_rows']} failed row(s)",
        }
    if candidate["missing_metric_rows"] > 0:
        return {
            "decision": "inconclusive",
            "reason": f"candidate has {candidate['missing_metric_rows']} row(s) missing the metric",
        }

    improvement = summary["improvement_pct"]
    if improvement is None:
        return {
            "decision": "inconclusive",
            "reason": "cannot compute total percentage improvement",
        }
    if improvement < acceptance_threshold_pct:
        return {
            "decision": "discard",
            "reason": (
                f"improvement {format_pct(improvement)} is below threshold "
                f"{format_pct(acceptance_threshold_pct)}"
            ),
        }

    worst_magnitude = summary["worst_regression_magnitude_pct"]
    if (
        regression_guard_pct is not None
        and worst_magnitude is not None
        and worst_magnitude > regression_guard_pct
    ):
        return {
            "decision": "discard",
            "reason": (
                f"worst regression {format_pct(worst_magnitude)} exceeds guard "
                f"{format_pct(regression_guard_pct)}"
            ),
        }

    return {
        "decision": "keep",
        "reason": "improvement passed threshold and regression guard",
    }


def format_number(value: float) -> str:
    if abs(value - round(value)) < 1e-9:
        return str(int(round(value)))
    return f"{value:.6f}"


def format_pct(value: float | None) -> str:
    if value is None:
        return "n/a"
    return f"{value:+.2f}%"


def print_single(summary: dict) -> None:
    print(f"metric: {summary['metric']}")
    print(f"csv: {summary['path']}")
    print(f"rows: {summary['rows']} used={summary['used_rows']} failed={summary['failed_rows']} missing_metric={summary['missing_metric_rows']}")
    print(f"total: {format_number(summary['total'])}")
    print("")
    print("scenario\tvalue")
    for scenario, value in sorted(summary["scenarios"].items()):
        print(f"{scenario}\t{format_number(value)}")


def print_compare(summary: dict) -> None:
    baseline = summary["baseline"]
    candidate = summary["candidate"]
    print(f"metric: {summary['metric']}")
    print(f"higher_is_better: {str(summary['higher_is_better']).lower()}")
    print(f"baseline: {baseline['path']}")
    print(f"candidate: {candidate['path']}")
    print(f"baseline_total: {format_number(baseline['total'])}")
    print(f"candidate_total: {format_number(candidate['total'])}")
    print(f"delta: {format_number(summary['delta'])} ({format_pct(summary['delta_pct'])})")
    print(f"improvement: {format_pct(summary['improvement_pct'])}")
    print(
        "worst_regression: "
        f"{summary['worst_regression_scenario'] or 'n/a'} "
        f"{format_pct(summary['worst_regression_pct'])}"
    )
    print(f"worst_regression_magnitude: {format_pct(summary['worst_regression_magnitude_pct'])}")
    if "decision" in summary:
        print(f"decision: {summary['decision']['decision']}")
        print(f"decision_reason: {summary['decision']['reason']}")
    print("")
    print("scenario\tbaseline\tcandidate\tdelta\tdelta_pct\timprovement_pct\tregression_pct")
    for row in summary["scenarios"]:
        print(
            f"{row['scenario']}\t"
            f"{format_number(row['baseline'])}\t"
            f"{format_number(row['candidate'])}\t"
            f"{format_number(row['delta'])}\t"
            f"{format_pct(row['delta_pct'])}\t"
            f"{format_pct(row['improvement_pct'])}\t"
            f"{format_pct(row['regression_pct'])}"
        )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Summarize or compare LORR26 benchmark CSV files for autoresearch."
    )
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--baseline", type=Path)
    parser.add_argument("--metric", default="finished tasks")
    direction = parser.add_mutually_exclusive_group()
    direction.add_argument("--higher-is-better", action="store_true")
    direction.add_argument("--lower-is-better", action="store_true")
    parser.add_argument(
        "--acceptance-threshold-pct",
        type=float,
        help="Minimum total improvement required for a keep decision.",
    )
    parser.add_argument(
        "--regression-guard-pct",
        type=float,
        help="Maximum allowed per-scenario regression magnitude.",
    )
    parser.add_argument("--json", action="store_true", dest="as_json")
    args = parser.parse_args()

    try:
        candidate = aggregate(args.candidate, args.metric)
    except OSError as ex:
        print(f"candidate CSV not readable: {args.candidate}: {ex}", file=sys.stderr)
        return 2
    if args.baseline is None:
        if args.as_json:
            print(json.dumps(candidate, indent=2, sort_keys=True))
        else:
            print_single(candidate)
        return 0

    try:
        baseline = aggregate(args.baseline, args.metric)
    except OSError as ex:
        print(f"baseline CSV not readable: {args.baseline}: {ex}", file=sys.stderr)
        return 2
    higher_is_better = not args.lower_is_better
    summary = compare(baseline, candidate, higher_is_better)
    if args.acceptance_threshold_pct is not None or args.regression_guard_pct is not None:
        summary["decision"] = decide(
            summary,
            acceptance_threshold_pct=args.acceptance_threshold_pct or 0.0,
            regression_guard_pct=args.regression_guard_pct,
        )
    if args.as_json:
        print(json.dumps(summary, indent=2, sort_keys=True))
    else:
        print_compare(summary)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
