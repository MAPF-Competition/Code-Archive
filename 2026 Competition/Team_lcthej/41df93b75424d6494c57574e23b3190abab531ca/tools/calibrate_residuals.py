#!/usr/bin/env python3
"""Build pessimistic local-to-online residual calibration for LoRR gates."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Mapping

from experiment_common import (
    infer_domain,
    mean,
    median,
    read_csv_rows,
    read_json,
    repo_root,
    to_float,
    utc_now_iso,
    write_json,
)
from paired_stats import row_metrics


def norm(value: Any) -> str:
    return str(value or "").strip().lower()


def infer_calibration_domain(case_id: str | None, input_path: str | None = None) -> str:
    text = " ".join(part for part in (case_id, input_path) if part).lower()
    if "paris" in text:
        return "city"
    if "sortation" in text:
        return "sortation"
    if "brc202d" in text:
        return "game"
    return infer_domain(case_id, input_path)


def aggregate(values: list[float], method: str) -> float | None:
    if not values:
        return None
    if method == "min":
        return min(values)
    if method == "median":
        return median(values)
    return mean(values)


class LocalIndex:
    def __init__(self) -> None:
        self.case_ratios: dict[str, list[float]] = {}
        self.domain_ratios: dict[str, list[float]] = {}
        self.all_ratios: list[float] = []

    def add(self, case_id: str, domain: str, ratio: float) -> None:
        if case_id:
            self.case_ratios.setdefault(case_id, []).append(ratio)
        if domain:
            self.domain_ratios.setdefault(domain, []).append(ratio)
        self.all_ratios.append(ratio)

    def expected(self, instance_id: str, domain: str) -> tuple[float | None, str]:
        if instance_id in self.case_ratios:
            value = mean(self.case_ratios[instance_id])
            return value, f"case:{instance_id}" if value is not None else "case_unavailable"
        if domain in self.domain_ratios:
            value = mean(self.domain_ratios[domain])
            return value, f"domain:{domain}" if value is not None else "domain_unavailable"
        value = mean(self.all_ratios)
        return value, "overall" if value is not None else "overall_unavailable"


def metadata_candidate(run_dir: Path) -> str:
    metadata_path = run_dir / "metadata.json"
    if not metadata_path.exists():
        return "unknown"
    try:
        metadata = read_json(metadata_path)
    except Exception:  # noqa: BLE001 - malformed metadata should not make calibration unusable.
        return "unknown"
    if isinstance(metadata, dict):
        return str(metadata.get("candidate") or "unknown")
    return "unknown"


def load_local_indexes(run_dirs: list[Path], candidate_filter: str | None = None) -> tuple[dict[str, LocalIndex], list[str]]:
    indexes: dict[str, LocalIndex] = {}
    warnings: list[str] = []
    for run_dir in run_dirs:
        cases_csv = run_dir / "cases.csv"
        if not cases_csv.exists():
            warnings.append(f"missing cases.csv: {run_dir}")
            continue
        candidate = metadata_candidate(run_dir)
        candidate_key = norm(candidate)
        if candidate_filter and candidate_key != norm(candidate_filter):
            warnings.append(f"skipped local run for candidate {candidate}: {run_dir}")
            continue
        rows = read_csv_rows(cases_csv)
        for raw in rows:
            row = row_metrics(raw)
            ratio = to_float(row.get("ratio"))
            if ratio is None:
                continue
            case_id = str(row.get("case_id") or "")
            domain = str(row.get("domain") or "")
            if not domain or domain == "unknown":
                domain = infer_calibration_domain(case_id, str(row.get("input") or ""))
            indexes.setdefault(candidate_key, LocalIndex()).add(case_id, domain, ratio)
            indexes.setdefault("__all__", LocalIndex()).add(case_id, domain, ratio)
    return indexes, warnings


def choose_local_index(indexes: Mapping[str, LocalIndex], candidate: str) -> tuple[LocalIndex | None, str]:
    candidate_key = norm(candidate)
    if candidate_key in indexes:
        return indexes[candidate_key], candidate_key
    if "__all__" in indexes:
        return indexes["__all__"], "__all__"
    return None, "unavailable"


def residual_bucket(instance_id: str, match_level: str, domain: str) -> tuple[str, dict[str, str]]:
    if match_level.startswith("case:"):
        return f"case:{instance_id}", {"case_id": instance_id}
    if domain and domain != "unknown":
        return f"domain:{domain}", {"domain": domain}
    return "default", {}


def build_calibration(
    run_dirs: list[Path],
    online_log: Path,
    candidate: str | None = None,
    aggregation: str = "mean",
    min_samples: int = 1,
) -> dict[str, Any]:
    indexes, warnings = load_local_indexes(run_dirs, candidate)
    rows = read_csv_rows(online_log) if online_log.exists() else []
    residuals_by_bucket: dict[str, list[float]] = {}
    bucket_meta: dict[str, dict[str, str]] = {}
    observations: list[dict[str, Any]] = []
    skipped: list[str] = list(warnings)

    for row in rows:
        online_candidate = str(row.get("candidate") or "")
        if candidate and norm(online_candidate) != norm(candidate):
            continue
        online_ratio = to_float(row.get("ratio"))
        instance_id = str(row.get("instance_id") or "")
        if online_ratio is None or not instance_id:
            skipped.append(f"skipped online row with missing ratio or instance_id: {row}")
            continue
        local_index, local_source = choose_local_index(indexes, online_candidate)
        if local_index is None:
            skipped.append(f"no local run available for online candidate {online_candidate}")
            continue
        domain = infer_calibration_domain(instance_id)
        expected, match_level = local_index.expected(instance_id, domain)
        if expected is None:
            skipped.append(f"no local expected ratio available for {instance_id}")
            continue
        raw_residual = online_ratio - expected
        pessimistic_residual = min(0.0, raw_residual)
        bucket, meta = residual_bucket(instance_id, match_level, domain)
        residuals_by_bucket.setdefault(bucket, []).append(pessimistic_residual)
        bucket_meta.setdefault(bucket, meta)
        observations.append(
            {
                "bucket": bucket,
                "candidate": online_candidate,
                "domain": domain,
                "instance_id": instance_id,
                "local_expected_ratio": expected,
                "local_match": match_level,
                "local_source": local_source,
                "online_ratio": online_ratio,
                "raw_residual": raw_residual,
                "stored_residual": pessimistic_residual,
            }
        )

    buckets: list[dict[str, Any]] = []
    default_values: list[float] = []
    for bucket, values in sorted(residuals_by_bucket.items()):
        if len(values) < min_samples:
            skipped.append(f"bucket {bucket} has {len(values)} samples below min_samples={min_samples}")
            continue
        value = aggregate(values, aggregation)
        if value is None:
            continue
        value = min(0.0, value)
        if bucket == "default":
            default_values.append(value)
            continue
        item: dict[str, Any] = {
            "key": bucket,
            "residual": value,
            "samples": len(values),
            "notes": f"calibrated by tools/calibrate_residuals.py using {aggregation} of negative local-to-online residuals",
        }
        item.update(bucket_meta.get(bucket, {}))
        buckets.append(item)

    default_residual = aggregate(default_values, aggregation)
    if default_residual is None:
        default_residual = 0.0
    default_residual = min(0.0, default_residual)

    return {
        "description": "Pessimistic local-to-online residual calibration. Values are added to local ratios only when negative; positive residuals are ignored by tools/gate.py.",
        "default_residual": default_residual,
        "manual_update": "Regenerate with tools/calibrate_residuals.py after online calibration rows are added, or edit buckets manually after postmortem.",
        "calibration_model": {
            "name": "local_online_residual_v1",
            "generated_at_utc": utc_now_iso(),
            "aggregation": aggregation,
            "min_samples": min_samples,
            "candidate_filter": candidate or "",
            "run_dirs": [str(path) for path in run_dirs],
            "online_log": str(online_log),
            "online_rows_read": len(rows),
            "observations_used": len(observations),
            "skipped": skipped,
        },
        "buckets": buckets,
        "observations": observations,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Generate gate residual calibration from local paired runs and online results.")
    parser.add_argument("--run-dir", type=Path, action="append", required=True, help="Local paired experiment run directory; may be repeated")
    parser.add_argument("--online-log", type=Path, default=Path("experiments/online_results.csv"), help="Online calibration CSV")
    parser.add_argument("--output", type=Path, default=Path("configs/gates/residuals.json"), help="Residual JSON output path")
    parser.add_argument("--candidate", help="Only use local and online rows for this candidate")
    parser.add_argument("--aggregation", choices=["mean", "median", "min"], default="mean", help="How to aggregate residuals in the same bucket")
    parser.add_argument("--min-samples", type=int, default=1, help="Minimum online observations required to emit a bucket")
    parser.add_argument("--print-json", action="store_true", help="Print generated residual JSON")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    root = repo_root()
    run_dirs = [path if path.is_absolute() else root / path for path in args.run_dir]
    online_log = args.online_log if args.online_log.is_absolute() else root / args.online_log
    output = args.output if args.output.is_absolute() else root / args.output
    data = build_calibration(run_dirs, online_log, args.candidate, args.aggregation, args.min_samples)
    write_json(output, data)
    if args.print_json:
        print(json.dumps(data, indent=2, sort_keys=True))
    else:
        print(output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
