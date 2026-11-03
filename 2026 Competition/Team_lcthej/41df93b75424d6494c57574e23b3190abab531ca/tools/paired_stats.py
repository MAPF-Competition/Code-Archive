#!/usr/bin/env python3
"""Compute paired candidate-vs-baseline statistics for LoRR experiments."""

from __future__ import annotations

import argparse
import csv
import json
import math
import random
from pathlib import Path
from typing import Any, Mapping

from experiment_common import (
    cvar_lower_tail,
    csv_bool,
    fmt_float,
    infer_domain,
    mean,
    median,
    percentile,
    read_csv_rows,
    to_float,
    to_int,
    write_csv_rows,
    write_json,
)

PAIR_FIELDS = [
    "case_id",
    "domain",
    "public",
    "input",
    "baseline_exit_code",
    "candidate_exit_code",
    "baseline_timeout",
    "candidate_timeout",
    "baseline_parse_success",
    "candidate_parse_success",
    "baseline_tasks",
    "candidate_tasks",
    "delta",
    "ratio",
    "log_ratio",
    "baseline_wall_time_sec",
    "candidate_wall_time_sec",
    "runtime_ratio",
    "baseline_result_json",
    "candidate_result_json",
]


def row_metrics(row: Mapping[str, Any]) -> dict[str, Any]:
    baseline_tasks = to_int(row.get("baseline_tasks"))
    candidate_tasks = to_int(row.get("candidate_tasks"))
    baseline_wall = to_float(row.get("baseline_wall_time_sec"))
    candidate_wall = to_float(row.get("candidate_wall_time_sec"))
    baseline_ok = csv_bool(row.get("baseline_parse_success")) and not csv_bool(row.get("baseline_timeout")) and baseline_tasks is not None
    candidate_ok = csv_bool(row.get("candidate_parse_success")) and not csv_bool(row.get("candidate_timeout")) and candidate_tasks is not None

    ratio: float | None = None
    delta: int | None = None
    log_ratio: float | None = None
    runtime_ratio: float | None = None
    if baseline_ok and candidate_ok:
        denominator = max(1, baseline_tasks or 0)
        ratio = float(candidate_tasks or 0) / float(denominator)
        delta = int(candidate_tasks or 0) - int(baseline_tasks or 0)
        log_ratio = math.log(max(ratio, 1e-12))
    if baseline_wall is not None and candidate_wall is not None and baseline_wall > 0:
        runtime_ratio = candidate_wall / baseline_wall

    domain = row.get("domain") or infer_domain(str(row.get("case_id") or ""), str(row.get("input") or ""))
    out = dict(row)
    out.update(
        {
            "domain": domain,
            "delta": delta,
            "ratio": ratio,
            "log_ratio": log_ratio,
            "runtime_ratio": runtime_ratio,
        }
    )
    return out


def bootstrap_lower_log_ratio(log_ratios: list[float], confidence: float = 0.95, samples: int = 1000) -> float | None:
    clean = [v for v in log_ratios if v is not None and not math.isnan(v)]
    if len(clean) < 3:
        return None
    rng = random.Random(0)
    means: list[float] = []
    n = len(clean)
    for _ in range(samples):
        draw = [clean[rng.randrange(n)] for _ in range(n)]
        means.append(sum(draw) / n)
    means.sort()
    idx = max(0, int((1.0 - confidence) * len(means)) - 1)
    return means[idx]


def summarize_rows(rows: list[Mapping[str, Any]]) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    enriched = [row_metrics(row) for row in rows]
    valid = [row for row in enriched if row.get("ratio") is not None]
    ratios = [float(row["ratio"]) for row in valid]
    log_ratios = [float(row["log_ratio"]) for row in valid if row.get("log_ratio") is not None]
    runtime_ratios = [float(row["runtime_ratio"]) for row in enriched if row.get("runtime_ratio") is not None]

    domains: dict[str, dict[str, Any]] = {}
    for row in valid:
        domain = str(row.get("domain") or "unknown")
        domains.setdefault(domain, {"count": 0, "ratios": []})
        domains[domain]["count"] += 1
        domains[domain]["ratios"].append(float(row["ratio"]))
    domain_summary = {
        domain: {
            "count": data["count"],
            "mean_ratio": mean(data["ratios"]),
            "min_ratio": min(data["ratios"]) if data["ratios"] else None,
        }
        for domain, data in sorted(domains.items())
    }

    summary: dict[str, Any] = {
        "case_count": len(enriched),
        "valid_pair_count": len(valid),
        "invalid_pair_count": len(enriched) - len(valid),
        "mean_ratio": mean(ratios),
        "median_ratio": median(ratios),
        "min_ratio": min(ratios) if ratios else None,
        "cvar10_ratio": cvar_lower_tail(ratios, 0.10),
        "runtime_p95_ratio": percentile(runtime_ratios, 0.95),
        "mean_log_ratio": mean(log_ratios),
        "paired_bootstrap_lower_95_log_ratio": bootstrap_lower_log_ratio(log_ratios),
        "domains": domain_summary,
        "zero_baseline_policy": "ratio uses candidate_tasks / max(1, baseline_tasks)",
        "log_ratio_policy": "valid zero ratios use log(max(ratio, 1e-12)); unavailable pairs remain blank",
    }
    return enriched, summary


def format_row_for_csv(row: Mapping[str, Any]) -> dict[str, Any]:
    out = dict(row)
    for key in ("ratio", "log_ratio", "runtime_ratio"):
        out[key] = fmt_float(to_float(out.get(key)))
    if out.get("delta") is None:
        out["delta"] = ""
    return out


def compute_from_cases(cases_csv: Path, output_json: Path | None = None, update_cases: bool = False) -> dict[str, Any]:
    rows = read_csv_rows(cases_csv)
    enriched, summary = summarize_rows(rows)
    if update_cases:
        fieldnames = list(PAIR_FIELDS)
        for row in enriched:
            for key in row.keys():
                if key not in fieldnames:
                    fieldnames.append(key)
        write_csv_rows(cases_csv, [format_row_for_csv(row) for row in enriched], fieldnames)
    if output_json:
        write_json(output_json, summary)
    return summary


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Compute paired candidate/baseline ratios and summaries from cases.csv.")
    parser.add_argument("--cases-csv", type=Path, required=True, help="Experiment cases.csv path")
    parser.add_argument("--output", type=Path, help="Path for paired_summary.json")
    parser.add_argument("--update-cases", action="store_true", help="Rewrite cases.csv with ratio/delta/log_ratio/runtime_ratio columns")
    parser.add_argument("--print-json", action="store_true", help="Print summary JSON to stdout")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    summary = compute_from_cases(args.cases_csv, args.output, args.update_cases)
    if args.print_json:
        print(json.dumps(summary, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
