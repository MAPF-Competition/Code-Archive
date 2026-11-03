#!/usr/bin/env python3
"""Evaluate conservative/exploratory gates for a LoRR experiment run."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path
from typing import Any, Mapping

from experiment_common import (
    ConfigError,
    csv_bool,
    cvar_lower_tail,
    fmt_float,
    load_json_yaml,
    mean,
    median,
    read_csv_rows,
    read_json,
    repo_root,
    to_float,
    write_json,
)
from paired_stats import compute_from_cases


def protected_check(root: Path, baseline_ref: str | None = None, track: str | None = None) -> dict[str, Any]:
    script = root / "tools" / "protected_diff_check.py"
    if not script.exists():
        return {"status": "unavailable", "returncode": 2, "stdout": "", "stderr": "tools/protected_diff_check.py not found"}
    cmd = [sys.executable, str(script)]
    if baseline_ref:
        cmd.extend(["--baseline-ref", baseline_ref])
    if track:
        cmd.extend(["--track", track])
    proc = subprocess.run(cmd, cwd=root, text=True, capture_output=True, check=False)
    if proc.returncode == 0:
        status = "pass"
    elif proc.returncode == 1:
        status = "changed"
    else:
        status = "unavailable"
    return {"status": status, "returncode": proc.returncode, "stdout": proc.stdout[-4096:], "stderr": proc.stderr[-4096:], "track": track or "strict"}


def hard_threshold(config: Mapping[str, Any], key: str, default: float | None = None) -> float | None:
    hard = config.get("hard_fail") or {}
    if not isinstance(hard, dict):
        return default
    return to_float(hard.get(key, default))


def soft_threshold(config: Mapping[str, Any], key: str, default: float | None = None) -> float | None:
    soft = config.get("soft_pass") or {}
    if not isinstance(soft, dict):
        return default
    return to_float(soft.get(key, default))


def fail_enabled(config: Mapping[str, Any], key: str, default: bool = True) -> bool:
    hard = config.get("hard_fail") or {}
    if not isinstance(hard, dict):
        return default
    return csv_bool(hard.get(key, default))


def compile_failed(metadata: Mapping[str, Any]) -> bool:
    build = metadata.get("build")
    if isinstance(build, dict):
        if build.get("compile_failure") is True or build.get("success") is False:
            return True
        exit_code = build.get("exit_code")
        try:
            if exit_code is not None and int(exit_code) != 0:
                return True
        except (TypeError, ValueError):
            pass
    return bool(metadata.get("compile_failure") is True)


def default_residuals_path(root: Path, config: Mapping[str, Any], explicit: Path | None = None) -> Path:
    if explicit is not None:
        return explicit if explicit.is_absolute() else root / explicit
    configured = config.get("residuals_path")
    if configured:
        path = Path(str(configured))
        return path if path.is_absolute() else root / path
    return root / "configs" / "gates" / "residuals.json"


def residual_lookup_maps(config: Mapping[str, Any]) -> tuple[dict[str, float], float | None]:
    lookup: dict[str, float] = {}
    default_value = to_float(config.get("default_residual"))
    residuals = config.get("residuals")
    if isinstance(residuals, dict):
        for key, value in residuals.items():
            numeric = to_float(value)
            if numeric is not None:
                lookup[str(key)] = numeric
    buckets = config.get("buckets")
    if isinstance(buckets, list):
        for bucket in buckets:
            if not isinstance(bucket, dict):
                continue
            numeric = to_float(bucket.get("residual"))
            if numeric is None:
                continue
            keys: list[str] = []
            if bucket.get("key"):
                keys.append(str(bucket["key"]))
            if bucket.get("domain"):
                keys.append(f"domain:{bucket['domain']}")
            if bucket.get("case_id"):
                keys.append(f"case:{bucket['case_id']}")
            if bucket.get("bucket"):
                keys.append(str(bucket["bucket"]))
            for key in keys:
                lookup[key] = numeric
    return lookup, default_value


def row_residual(row: Mapping[str, Any], lookup: Mapping[str, float], default_value: float | None) -> tuple[float | None, str | None]:
    case_id = str(row.get("case_id") or "")
    domain = str(row.get("domain") or "unknown")
    public = str(row.get("public") or "").lower()
    candidates = [
        f"case:{case_id}",
        f"domain:{domain}|public:{public}",
        f"domain:{domain}",
        domain,
        "default",
    ]
    for key in candidates:
        if key in lookup:
            return min(0.0, float(lookup[key])), key
    if default_value is not None:
        return min(0.0, float(default_value)), "default_residual"
    return None, None


def apply_residuals(rows: list[dict[str, str]], root: Path, config: Mapping[str, Any], residuals_path: Path | None = None) -> dict[str, Any]:
    path = default_residuals_path(root, config, residuals_path)
    if not path.exists():
        return {
            "status": "N/A",
            "path": str(path),
            "reason": "residual config not found; local ratios are unadjusted",
            "adjusted_mean_ratio": None,
            "adjusted_median_ratio": None,
            "adjusted_cvar10_ratio": None,
            "adjusted_min_ratio": None,
            "rows": [],
        }
    try:
        residual_config = read_json(path)
    except Exception as exc:  # noqa: BLE001 - gate should report malformed calibration data.
        return {
            "status": "invalid",
            "path": str(path),
            "reason": f"could not read residual config: {exc}",
            "adjusted_mean_ratio": None,
            "adjusted_median_ratio": None,
            "adjusted_cvar10_ratio": None,
            "adjusted_min_ratio": None,
            "rows": [],
        }
    if not isinstance(residual_config, dict):
        return {
            "status": "invalid",
            "path": str(path),
            "reason": "residual config top level is not an object",
            "adjusted_mean_ratio": None,
            "adjusted_median_ratio": None,
            "adjusted_cvar10_ratio": None,
            "adjusted_min_ratio": None,
            "rows": [],
        }
    lookup, default_value = residual_lookup_maps(residual_config)
    adjusted_values: list[float] = []
    details: list[dict[str, Any]] = []
    for row in rows:
        ratio = to_float(row.get("ratio"))
        if ratio is None:
            continue
        residual, bucket = row_residual(row, lookup, default_value)
        if residual is None:
            adjusted = ratio
            residual = 0.0
            bucket = "N/A"
        else:
            adjusted = max(0.0, ratio + residual)
        adjusted_values.append(adjusted)
        details.append({
            "case_id": row.get("case_id"),
            "domain": row.get("domain"),
            "ratio": ratio,
            "residual": residual,
            "adjusted_ratio": adjusted,
            "bucket": bucket,
        })
    return {
        "status": "available",
        "path": str(path),
        "reason": "negative residuals are added to local ratios; positive residuals are ignored for pessimistic calibration",
        "adjusted_mean_ratio": mean(adjusted_values),
        "adjusted_median_ratio": median(adjusted_values),
        "adjusted_cvar10_ratio": cvar_lower_tail(adjusted_values, 0.10),
        "adjusted_min_ratio": min(adjusted_values) if adjusted_values else None,
        "rows": details,
    }


def candidate_is_parity(metadata: Mapping[str, Any]) -> bool:
    candidate = str(metadata.get("candidate") or "").strip().lower()
    return candidate in {"", "baseline", "baseline_parity", "parity", "parity-build", "official-baseline"}


def decide_submission_status(failures: list[str], metadata: Mapping[str, Any], paired: Mapping[str, Any], soft: Mapping[str, Any], residual: Mapping[str, Any]) -> str:
    if failures:
        return "NO_SUBMIT"
    if candidate_is_parity(metadata):
        return "PASS_SUBMIT_PARITY_ONLY"
    if to_float(paired.get("valid_pair_count")) in (None, 0.0):
        return "PASS_SUBMIT_PARITY_ONLY"
    adjusted_mean = to_float(residual.get("adjusted_mean_ratio"))
    adjusted_median = to_float(residual.get("adjusted_median_ratio"))
    mean_ratio = adjusted_mean if adjusted_mean is not None else to_float(paired.get("mean_ratio"))
    median_ratio = adjusted_median if adjusted_median is not None else to_float(paired.get("median_ratio"))
    mean_pass = soft.get("residual_adjusted_mean_ratio_pass")
    if mean_pass is None:
        mean_pass = soft.get("mean_ratio_pass")
    median_pass = soft.get("residual_adjusted_median_ratio_pass")
    if median_pass is None:
        median_pass = soft.get("median_ratio_pass")
    if mean_pass is None:
        mean_pass = mean_ratio is not None and mean_ratio >= 1.0
    if median_pass is None:
        median_pass = median_ratio is not None and median_ratio >= 1.0
    return "PASS_SUBMIT_CANDIDATE" if mean_pass and median_pass else "PASS_SUBMIT_PARITY_ONLY"


def evaluate_run(
    run_dir: Path,
    config_path: Path,
    protected_baseline_ref: str | None = None,
    skip_protected_check: bool = False,
    residuals_path: Path | None = None,
    protected_track: str | None = None,
) -> tuple[bool, dict[str, Any], str]:
    config = load_json_yaml(config_path)
    root = repo_root(run_dir)
    cases_csv = run_dir / "cases.csv"
    paired_json = run_dir / "paired_summary.json"
    metadata_path = run_dir / "metadata.json"
    failures: list[str] = []
    warnings: list[str] = []

    if not cases_csv.exists():
        failures.append(f"missing cases.csv at {cases_csv}")
        rows: list[dict[str, str]] = []
        paired = {}
    else:
        paired = compute_from_cases(cases_csv, paired_json, update_cases=True)
        rows = read_csv_rows(cases_csv)

    metadata: dict[str, Any] = {}
    if metadata_path.exists():
        try:
            metadata = read_json(metadata_path)
        except Exception as exc:  # noqa: BLE001 - report malformed metadata as a gate failure.
            failures.append(f"metadata.json is unreadable: {exc}")
    else:
        warnings.append("metadata.json missing; compile/build metadata unavailable")

    if compile_failed(metadata):
        failures.append("compile failure recorded in metadata")

    protected_result = {"status": "skipped", "returncode": None, "stdout": "", "stderr": ""}
    if not skip_protected_check:
        configured_track = protected_track or str(config.get("protected_track") or "combined")
        protected_result = protected_check(root, protected_baseline_ref, configured_track)
        if protected_result["status"] == "changed":
            failures.append("protected-file change detected")
        elif protected_result["status"] == "unavailable":
            message = "protected-file check unavailable or limited; see gate_summary.json"
            if fail_enabled(config, "protected_file_check_unavailable", False):
                failures.append(message)
            else:
                warnings.append(message)

    for row in rows:
        cid = row.get("case_id") or "<unknown>"
        if csv_bool(row.get("baseline_timeout")) or csv_bool(row.get("candidate_timeout")):
            failures.append(f"timeout in paired case {cid}")
        if not csv_bool(row.get("baseline_parse_success")) or not csv_bool(row.get("candidate_parse_success")):
            failures.append(f"invalid output parse in paired case {cid}")

    public_threshold = hard_threshold(config, "any_public_case_ratio_below", 0.995)
    if public_threshold is not None:
        for row in rows:
            if not csv_bool(row.get("public", True)):
                continue
            ratio = to_float(row.get("ratio"))
            if ratio is not None and ratio < public_threshold:
                failures.append(f"public case {row.get('case_id')} ratio {ratio:.6f} below {public_threshold:.6f}")

    domain_threshold = hard_threshold(config, "worst_domain_mean_ratio_below", 0.998)
    if domain_threshold is not None:
        domain_means = [to_float(data.get("mean_ratio")) for data in (paired.get("domains") or {}).values()]
        domain_means = [value for value in domain_means if value is not None]
        if domain_means and min(domain_means) < domain_threshold:
            failures.append(f"worst domain mean ratio {min(domain_means):.6f} below {domain_threshold:.6f}")

    cvar_threshold = hard_threshold(config, "cvar10_ratio_below", hard_threshold(config, "cvar_10_ratio_below", 0.997))
    cvar = to_float(paired.get("cvar10_ratio"))
    if cvar_threshold is not None and cvar is not None and cvar < cvar_threshold:
        failures.append(f"CVaR10 ratio {cvar:.6f} below {cvar_threshold:.6f}")

    runtime_threshold = hard_threshold(config, "runtime_p95_ratio_above", 1.05)
    runtime_p95 = to_float(paired.get("runtime_p95_ratio"))
    if runtime_threshold is not None and runtime_p95 is not None and runtime_p95 > runtime_threshold:
        failures.append(f"runtime p95 ratio {runtime_p95:.6f} above {runtime_threshold:.6f}")

    residual = apply_residuals(rows, root, config, residuals_path)
    if residual.get("status") == "invalid":
        failures.append(f"residual calibration invalid: {residual.get('reason')}")
    adjusted_min = to_float(residual.get("adjusted_min_ratio"))
    adjusted_cvar = to_float(residual.get("adjusted_cvar10_ratio"))
    adjusted_mean = to_float(residual.get("adjusted_mean_ratio"))
    if public_threshold is not None and adjusted_min is not None and adjusted_min < public_threshold:
        failures.append(f"residual-adjusted minimum ratio {adjusted_min:.6f} below public threshold {public_threshold:.6f}")
    if cvar_threshold is not None and adjusted_cvar is not None and adjusted_cvar < cvar_threshold:
        failures.append(f"residual-adjusted CVaR10 ratio {adjusted_cvar:.6f} below {cvar_threshold:.6f}")
    if domain_threshold is not None and residual.get("rows"):
        by_domain: dict[str, list[float]] = {}
        for item in residual.get("rows") or []:
            domain = str(item.get("domain") or "unknown")
            value = to_float(item.get("adjusted_ratio"))
            if value is not None:
                by_domain.setdefault(domain, []).append(value)
        adjusted_domain_means = [mean(values) for values in by_domain.values()]
        adjusted_domain_means = [value for value in adjusted_domain_means if value is not None]
        if adjusted_domain_means and min(adjusted_domain_means) < domain_threshold:
            failures.append(f"residual-adjusted worst domain mean ratio {min(adjusted_domain_means):.6f} below {domain_threshold:.6f}")

    soft: dict[str, Any] = {
        "mean_ratio": paired.get("mean_ratio"),
        "median_ratio": paired.get("median_ratio"),
        "paired_bootstrap_lower_95_log_ratio": paired.get("paired_bootstrap_lower_95_log_ratio"),
        "bootstrap_status": "available" if paired.get("paired_bootstrap_lower_95_log_ratio") is not None else "N/A",
        "residual_adjusted_mean_ratio": adjusted_mean,
        "residual_adjusted_median_ratio": residual.get("adjusted_median_ratio"),
        "residual_adjusted_cvar10_ratio": adjusted_cvar,
    }
    mean_threshold = soft_threshold(config, "mean_ratio_above")
    median_threshold = soft_threshold(config, "median_ratio_above")
    bootstrap_threshold = soft_threshold(config, "paired_bootstrap_lower_95_log_ratio_above")
    soft["mean_ratio_pass"] = None if mean_threshold is None or soft["mean_ratio"] is None else soft["mean_ratio"] > mean_threshold
    soft["median_ratio_pass"] = None if median_threshold is None or soft["median_ratio"] is None else soft["median_ratio"] > median_threshold
    soft["bootstrap_pass"] = None if bootstrap_threshold is None or soft["paired_bootstrap_lower_95_log_ratio"] is None else soft["paired_bootstrap_lower_95_log_ratio"] > bootstrap_threshold
    soft["residual_adjusted_mean_ratio_pass"] = None if mean_threshold is None or adjusted_mean is None else adjusted_mean > mean_threshold
    soft["residual_adjusted_median_ratio_pass"] = None if median_threshold is None or residual.get("adjusted_median_ratio") is None else to_float(residual.get("adjusted_median_ratio")) > median_threshold

    submission_status = decide_submission_status(failures, metadata, paired, soft, residual)
    thresholds = {
        "any_public_case_ratio_below": public_threshold,
        "worst_domain_mean_ratio_below": domain_threshold,
        "cvar10_ratio_below": cvar_threshold,
        "runtime_p95_ratio_above": runtime_threshold,
        "mean_ratio_above": mean_threshold,
        "median_ratio_above": median_threshold,
        "paired_bootstrap_lower_95_log_ratio_above": bootstrap_threshold,
    }

    summary = {
        "pass": not failures,
        "failures": failures,
        "warnings": warnings,
        "run_dir": str(run_dir),
        "config": str(config_path),
        "paired_summary": paired,
        "soft_metrics": soft,
        "residual_adjustment": residual,
        "submission_status": submission_status,
        "thresholds": thresholds,
        "protected_check": protected_result,
    }
    write_json(run_dir / "gate_summary.json", summary)
    report = render_report(summary)
    (run_dir / "gate_report.md").write_text(report, encoding="utf-8")
    return not failures, summary, report


def render_report(summary: Mapping[str, Any]) -> str:
    paired = summary.get("paired_summary") or {}
    soft = summary.get("soft_metrics") or {}
    lines = [
        "# Gate Report",
        "",
        f"Submission decision: {summary.get('submission_status', 'NO_SUBMIT')}",
        f"Hard gate result: {'PASS' if summary.get('pass') else 'FAIL'}",
        "",
        "## Hard-fail results",
    ]
    failures = summary.get("failures") or []
    if failures:
        for failure in failures:
            lines.append(f"- FAIL: {failure}")
    else:
        lines.append("- No hard-fail condition was triggered.")
    warnings = summary.get("warnings") or []
    if warnings:
        lines.extend(["", "## Warnings"])
        for warning in warnings:
            lines.append(f"- {warning}")
    lines.extend(
        [
            "",
            "## Paired summary",
            f"- Cases: {paired.get('case_count', 'N/A')}",
            f"- Valid pairs: {paired.get('valid_pair_count', 'N/A')}",
            f"- Mean ratio: {fmt_float(to_float(paired.get('mean_ratio')))}",
            f"- Median ratio: {fmt_float(to_float(paired.get('median_ratio')))}",
            f"- CVaR10 ratio: {fmt_float(to_float(paired.get('cvar10_ratio')))}",
            f"- Runtime p95 ratio: {fmt_float(to_float(paired.get('runtime_p95_ratio')))}",
            "",
            "## Soft-pass metrics",
            f"- Bootstrap lower 95% log-ratio: {fmt_float(to_float(soft.get('paired_bootstrap_lower_95_log_ratio'))) or 'N/A'}",
            f"- Bootstrap status: {soft.get('bootstrap_status', 'N/A')}",
            f"- Mean-ratio soft pass: {soft.get('mean_ratio_pass')}",
            f"- Median-ratio soft pass: {soft.get('median_ratio_pass')}",
        ]
    )
    residual = summary.get("residual_adjustment") or {}
    lines.extend([
        "",
        "## Residual calibration",
        f"- Status: {residual.get('status', 'N/A')}",
        f"- Path: {residual.get('path', 'N/A')}",
        f"- Reason: {residual.get('reason', 'N/A')}",
        f"- Adjusted mean ratio: {fmt_float(to_float(residual.get('adjusted_mean_ratio'))) or 'N/A'}",
        f"- Adjusted median ratio: {fmt_float(to_float(residual.get('adjusted_median_ratio'))) or 'N/A'}",
        f"- Adjusted CVaR10 ratio: {fmt_float(to_float(residual.get('adjusted_cvar10_ratio'))) or 'N/A'}",
        "",
        "## Gate thresholds",
    ])
    thresholds = summary.get("thresholds") or {}
    if thresholds:
        for key, value in sorted(thresholds.items()):
            lines.append(f"- {key}: {fmt_float(to_float(value)) if to_float(value) is not None else 'N/A'}")
    else:
        lines.append("- N/A")
    lines.extend([
        "",
        "## Final pre-submit status rules",
        "- `NO_SUBMIT`: any hard failure, invalid residual config, timeout, invalid output, protected-file change, or residual-adjusted threshold failure.",
        "- `PASS_SUBMIT_PARITY_ONLY`: hard gate passes but the branch is baseline/parity or soft evidence is insufficient for a candidate submission.",
        "- `PASS_SUBMIT_CANDIDATE`: hard gate passes and the candidate clears soft mean/median evidence after pessimistic residual adjustment.",
    ])
    domains = (paired.get("domains") or {}) if isinstance(paired, dict) else {}
    if domains:
        lines.extend(["", "## Domains", "", "| Domain | Count | Mean ratio | Min ratio |", "|---|---:|---:|---:|"])
        for domain, data in sorted(domains.items()):
            lines.append(
                f"| {domain} | {data.get('count', '')} | {fmt_float(to_float(data.get('mean_ratio')))} | {fmt_float(to_float(data.get('min_ratio')))} |"
            )
    lines.append("")
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Evaluate a LoRR experiment run against a gate config.")
    parser.add_argument("--run-dir", type=Path, required=True, help="Experiment output directory")
    parser.add_argument("--config", type=Path, default=Path("configs/gates/conservative.yaml"), help="Gate config .yaml using JSON-compatible syntax")
    parser.add_argument("--protected-baseline-ref", help="Optional git baseline ref for tools/protected_diff_check.py")
    parser.add_argument("--protected-track", choices=["combined", "scheduler", "executor", "all", "strict"], help="Track policy passed to tools/protected_diff_check.py")
    parser.add_argument("--skip-protected-check", action="store_true", help="Skip invoking the protected-file checker")
    parser.add_argument("--residuals", type=Path, help="Optional residual calibration JSON path; defaults to configs/gates/residuals.json")
    parser.add_argument("--print-json", action="store_true", help="Print gate_summary.json to stdout")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        ok, summary, _report = evaluate_run(args.run_dir, args.config, args.protected_baseline_ref, args.skip_protected_check, args.residuals, args.protected_track)
    except ConfigError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    if args.print_json:
        print(json.dumps(summary, indent=2, sort_keys=True))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
