#!/usr/bin/env python3
"""Run paired baseline/candidate variants over a configured case matrix."""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import Any, Mapping

from experiment_common import (
    DEFAULT_BINARY,
    EXPERIMENT_ENV_OFF,
    ConfigError,
    env_from_pairs,
    experiment_dir_name,
    infer_domain,
    load_json_yaml,
    merge_env,
    metadata,
    repo_root,
    write_csv_rows,
    write_json,
)
from paired_stats import PAIR_FIELDS, compute_from_cases
from run_case import run_case
import gate as gate_tool


def sanitize_id(value: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", value).strip("_") or "case"


def variant_env(bench: Mapping[str, Any], candidate_config: Mapping[str, Any], variant: str, cli_env: Mapping[str, str] | None = None) -> dict[str, str]:
    bench_variant = ((bench.get("variants") or {}).get(variant) or {}) if isinstance(bench.get("variants"), dict) else {}
    candidate_variant = ((candidate_config.get("variants") or {}).get(variant) or {}) if isinstance(candidate_config.get("variants"), dict) else {}
    return merge_env(
        EXPERIMENT_ENV_OFF,
        bench_variant.get("env") if isinstance(bench_variant, dict) else None,
        candidate_variant.get("env") if isinstance(candidate_variant, dict) else None,
        cli_env if variant == "candidate" else None,
    )


def enabled_cases(config: Mapping[str, Any], max_cases: int | None = None) -> list[dict[str, Any]]:
    cases = config.get("cases")
    if not isinstance(cases, list):
        raise ConfigError("benchmark config must contain a cases list")
    selected: list[dict[str, Any]] = []
    for index, case in enumerate(cases):
        if not isinstance(case, dict):
            raise ConfigError(f"case #{index} must be an object")
        if case.get("enabled", True) is False:
            continue
        if not case.get("input"):
            raise ConfigError(f"case #{index} is enabled but has no input path")
        selected.append(dict(case))
        if max_cases is not None and len(selected) >= max_cases:
            break
    return selected


def require_existing(path: Path, description: str) -> None:
    if not path.exists():
        raise ConfigError(f"{description} not found: {path}")


def run_matrix(
    config_path: Path,
    candidate_config_path: Path | None,
    output_dir: Path | None = None,
    binary: Path | None = None,
    max_cases: int | None = None,
    case_timeout_sec: float | None = None,
    candidate_name: str | None = None,
    cli_candidate_env: Mapping[str, str] | None = None,
    gate_config: Path | None = None,
    protected_baseline_ref: str | None = None,
    skip_protected_check: bool = False,
    protected_track: str | None = None,
) -> Path:
    root = repo_root()
    bench = load_json_yaml(config_path)
    candidate_config = load_json_yaml(candidate_config_path) if candidate_config_path else {}
    candidate = candidate_name or str(candidate_config.get("candidate") or bench.get("candidate") or "candidate")
    baseline_sha = str(candidate_config.get("baseline_sha") or "") or None
    if output_dir is None:
        output_dir = root / "experiments" / experiment_dir_name(candidate, root)
    output_dir.mkdir(parents=True, exist_ok=True)
    per_case_dir = output_dir / "per_case"
    per_case_dir.mkdir(parents=True, exist_ok=True)

    binary_path = Path(binary or bench.get("binary") or candidate_config.get("binary") or DEFAULT_BINARY)
    if not binary_path.is_absolute():
        binary_path = root / binary_path
    require_existing(binary_path, "solver binary")

    base_env = variant_env(bench, candidate_config, "baseline")
    cand_env = variant_env(bench, candidate_config, "candidate", cli_candidate_env)
    combined_env = {"baseline": base_env, "candidate": cand_env}
    meta = metadata(candidate, baseline_sha=baseline_sha, env=combined_env, root=root)
    meta.update(
        {
            "benchmark_config": str(config_path),
            "candidate_config": str(candidate_config_path) if candidate_config_path else "unavailable",
            "binary": str(binary_path),
        }
    )
    write_json(output_dir / "metadata.json", meta)

    config_extra_args = [str(arg) for arg in bench.get("extra_args", [])]
    rows: list[dict[str, Any]] = []
    for case in enabled_cases(bench, max_cases):
        case_id = sanitize_id(str(case.get("id") or Path(str(case["input"])).stem))
        input_path = Path(str(case["input"]))
        if not input_path.is_absolute():
            input_path = root / input_path
        require_existing(input_path, f"input for case {case_id}")
        timeout = float(case_timeout_sec if case_timeout_sec is not None else case.get("timeout_sec", bench.get("timeout_sec", 900)))
        case_extra_args = config_extra_args + [str(arg) for arg in case.get("extra_args", [])]

        baseline_output = per_case_dir / f"{case_id}_baseline.output.json"
        candidate_output = per_case_dir / f"{case_id}_candidate.output.json"
        baseline_result = per_case_dir / f"{case_id}_baseline.run.json"
        candidate_result = per_case_dir / f"{case_id}_candidate.run.json"

        baseline = run_case(
            binary_path,
            input_path,
            baseline_output,
            timeout,
            env_overrides=base_env,
            result_json=baseline_result,
            case_id=case_id,
            variant="baseline",
            extra_args=case_extra_args,
        )
        candidate_run = run_case(
            binary_path,
            input_path,
            candidate_output,
            timeout,
            env_overrides=cand_env,
            result_json=candidate_result,
            case_id=case_id,
            variant="candidate",
            extra_args=case_extra_args,
        )

        rows.append(
            {
                "case_id": case_id,
                "domain": str(case.get("domain") or infer_domain(case_id, str(input_path))),
                "public": str(case.get("public", True)).lower(),
                "input": str(input_path),
                "baseline_exit_code": baseline.get("exit_code"),
                "candidate_exit_code": candidate_run.get("exit_code"),
                "baseline_timeout": baseline.get("timeout"),
                "candidate_timeout": candidate_run.get("timeout"),
                "baseline_parse_success": baseline.get("parse_success"),
                "candidate_parse_success": candidate_run.get("parse_success"),
                "baseline_tasks": baseline.get("completed_tasks"),
                "candidate_tasks": candidate_run.get("completed_tasks"),
                "delta": "",
                "ratio": "",
                "log_ratio": "",
                "baseline_wall_time_sec": baseline.get("wall_time_sec"),
                "candidate_wall_time_sec": candidate_run.get("wall_time_sec"),
                "runtime_ratio": "",
                "baseline_result_json": str(baseline_result),
                "candidate_result_json": str(candidate_result),
            }
        )

    cases_csv = output_dir / "cases.csv"
    write_csv_rows(cases_csv, rows, PAIR_FIELDS)
    compute_from_cases(cases_csv, output_dir / "paired_summary.json", update_cases=True)

    # The Batch 2 output schema requires a gate report alongside paired stats.
    gate_config = gate_config or (root / "configs" / "gates" / "conservative.yaml")
    if not gate_config.is_absolute():
        gate_config = root / gate_config
    gate_tool.evaluate_run(output_dir, gate_config, protected_baseline_ref, skip_protected_check, protected_track=protected_track)
    return output_dir


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Run a paired baseline/candidate LoRR experiment matrix.")
    parser.add_argument("--config", type=Path, required=True, help="Benchmark config .yaml using JSON-compatible syntax")
    parser.add_argument("--candidate-config", type=Path, default=Path("configs/candidates/baseline_parity.yaml"), help="Candidate config .yaml using JSON-compatible syntax")
    parser.add_argument("--output-dir", type=Path, help="Experiment output directory; defaults under experiments/")
    parser.add_argument("--binary", type=Path, help="Solver binary path; overrides config")
    parser.add_argument("--candidate", help="Candidate name override for metadata/output directory")
    parser.add_argument("--max-cases", type=int, help="Limit to the first N enabled cases")
    parser.add_argument("--case-timeout-sec", type=float, help="Override every case timeout")
    parser.add_argument("--candidate-env", action="append", default=[], help="Extra candidate-only env override KEY=VALUE")
    parser.add_argument("--gate-config", type=Path, default=Path("configs/gates/conservative.yaml"), help="Gate config .yaml using JSON-compatible syntax")
    parser.add_argument("--protected-baseline-ref", help="Optional git baseline ref for protected-file check")
    parser.add_argument("--protected-track", choices=["combined", "scheduler", "executor", "all", "strict"], help="Track policy passed to protected-file check")
    parser.add_argument("--skip-protected-check", action="store_true", help="Skip protected-file checker when producing gate_report.md")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        out_dir = run_matrix(
            args.config,
            args.candidate_config,
            output_dir=args.output_dir,
            binary=args.binary,
            max_cases=args.max_cases,
            case_timeout_sec=args.case_timeout_sec,
            candidate_name=args.candidate,
            cli_candidate_env=env_from_pairs(args.candidate_env),
            gate_config=args.gate_config,
            protected_baseline_ref=args.protected_baseline_ref,
            skip_protected_check=args.skip_protected_check,
            protected_track=args.protected_track,
        )
    except ConfigError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    print(out_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
