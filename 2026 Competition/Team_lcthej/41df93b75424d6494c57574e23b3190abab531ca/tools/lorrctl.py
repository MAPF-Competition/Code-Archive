#!/usr/bin/env python3
"""Top-level command dispatcher for the LoRR optimization experiment harness."""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

from experiment_common import EXPERIMENT_ENV_OFF, env_from_pairs, repo_root, write_json
import gate as gate_tool
import calibrate_residuals as calibrate_residuals_tool
import paired_stats
import report as report_tool
import run_case as run_case_tool
import run_matrix as run_matrix_tool
import update_online_log as update_online_log_tool


def cmd_build(args: argparse.Namespace) -> int:
    root = repo_root()
    script = root / "compile.sh"
    if not script.exists():
        print(f"ERROR: compile script not found: {script}", file=sys.stderr)
        return 2
    command = ["./compile.sh"]
    if os.name == "nt":
        bash = shutil.which("bash")
        if not bash:
            print(
                "ERROR: ./compile.sh requires a POSIX shell and C++ toolchain. "
                "Run this command inside WSL/Linux, or install Bash/CMake/G++/Boost "
                "and ensure bash is on PATH.",
                file=sys.stderr,
            )
            return 2
        command = [bash, str(script)]
    proc = subprocess.run(command, cwd=root, text=True, check=False)
    return proc.returncode


def cmd_run(args: argparse.Namespace) -> int:
    env = env_from_pairs(args.env)
    result = run_case_tool.run_case(
        args.binary,
        args.input_json,
        args.output,
        args.timeout_sec,
        env_overrides=env,
        result_json=args.result_json,
        case_id=args.case_id,
        variant=args.variant,
        extra_args=args.extra_arg,
    )
    if args.print_json:
        import json

        print(json.dumps(result, indent=2, sort_keys=True))
    return 0 if (not result["timeout"] and result["exit_code"] == 0 and result["parse_success"]) else 1


def cmd_matrix(args: argparse.Namespace) -> int:
    try:
        out_dir = run_matrix_tool.run_matrix(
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
    except Exception as exc:  # noqa: BLE001 - command dispatcher should render actionable failures.
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    print(out_dir)
    return 0


def cmd_compare(args: argparse.Namespace) -> int:
    summary = paired_stats.compute_from_cases(args.cases_csv, args.output, args.update_cases)
    if args.print_json:
        import json

        print(json.dumps(summary, indent=2, sort_keys=True))
    return 0


def cmd_gate(args: argparse.Namespace) -> int:
    try:
        ok, summary, _ = gate_tool.evaluate_run(args.run_dir, args.config, args.protected_baseline_ref, args.skip_protected_check, args.residuals, args.protected_track)
    except Exception as exc:  # noqa: BLE001 - command dispatcher should render actionable failures.
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    if args.print_json:
        import json

        print(json.dumps(summary, indent=2, sort_keys=True))
    return 0 if ok else 1


def cmd_report(args: argparse.Namespace) -> int:
    rendered = report_tool.render_run_report(args.run_dir)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered, encoding="utf-8")
    print(rendered)
    return 0


def cmd_new_candidate(args: argparse.Namespace) -> int:
    name = args.name.strip()
    if not name:
        print("ERROR: candidate name cannot be empty", file=sys.stderr)
        return 2
    dest = args.output or Path("configs/candidates") / f"{name}.yaml"
    if dest.exists() and not args.force:
        print(f"ERROR: {dest} already exists; pass --force to overwrite", file=sys.stderr)
        return 2
    data = {
        "candidate": name,
        "description": "Baseline-parity candidate scaffold. Add opt-in candidate env only in later batches.",
        "binary": "./build/lifelong",
        "variants": {
            "baseline": {"env": EXPERIMENT_ENV_OFF},
            "candidate": {"env": EXPERIMENT_ENV_OFF},
        },
    }
    write_json(dest, data)
    print(dest)
    return 0


def cmd_record_online(args: argparse.Namespace) -> int:
    forwarded = ["--log", str(args.log), args.online_command]
    if args.online_command == "list" and args.limit is not None:
        forwarded.extend(["--limit", str(args.limit)])
    elif args.online_command == "add":
        for option_name, value in (
            ("--date-utc", args.date_utc),
            ("--submission-id", args.submission_id),
            ("--branch", args.branch),
            ("--git-sha", args.git_sha),
            ("--candidate", args.candidate),
            ("--enabled-modules", args.enabled_modules),
            ("--local-gate", args.local_gate),
            ("--online-score", args.online_score),
            ("--instance-id", args.instance_id),
            ("--online-tasks", args.online_tasks),
            ("--baseline-or-prev-tasks", args.baseline_or_prev_tasks),
            ("--notes", args.notes),
        ):
            if value is not None:
                forwarded.extend([option_name, str(value)])
    return update_online_log_tool.main(forwarded)


def cmd_calibrate_residuals(args: argparse.Namespace) -> int:
    forwarded = []
    for run_dir in args.run_dir:
        forwarded.extend(["--run-dir", str(run_dir)])
    forwarded.extend(["--online-log", str(args.online_log)])
    forwarded.extend(["--output", str(args.output)])
    forwarded.extend(["--aggregation", args.aggregation])
    forwarded.extend(["--min-samples", str(args.min_samples)])
    if args.candidate:
        forwarded.extend(["--candidate", args.candidate])
    if args.print_json:
        forwarded.append("--print-json")
    return calibrate_residuals_tool.main(forwarded)


def add_run_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--binary", type=Path, required=True, help="Path to LoRR executable, usually ./build/lifelong")
    parser.add_argument("--input", "--input-json", dest="input_json", type=Path, required=True, help="Input problem JSON")
    parser.add_argument("--output", type=Path, required=True, help="Output JSON path passed to the solver")
    parser.add_argument("--timeout", "--timeout-sec", dest="timeout_sec", type=float, default=900.0, help="Wall-clock timeout in seconds")
    parser.add_argument("--env", action="append", default=[], help="Environment override KEY=VALUE; may be repeated")
    parser.add_argument("--result-json", type=Path, help="Structured run result JSON path")
    parser.add_argument("--case-id", help="Optional case identifier")
    parser.add_argument("--variant", help="Optional variant label")
    parser.add_argument("--extra-arg", action="append", default=[], help="Extra solver command argument; may be repeated")
    parser.add_argument("--print-json", action="store_true", help="Print structured result JSON")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="LoRR optimization experiment harness controller.")
    sub = parser.add_subparsers(dest="command", required=True)

    build = sub.add_parser("build", help="Invoke ./compile.sh")
    build.set_defaults(func=cmd_build)

    run = sub.add_parser("run", help="Run one case and capture structured metadata")
    add_run_args(run)
    run.set_defaults(func=cmd_run)

    matrix = sub.add_parser("matrix", help="Run paired baseline/candidate variants over a benchmark config")
    matrix.add_argument("--config", type=Path, required=True, help="Benchmark config .yaml using JSON-compatible syntax")
    matrix.add_argument("--candidate-config", type=Path, default=Path("configs/candidates/baseline_parity.yaml"), help="Candidate config .yaml using JSON-compatible syntax")
    matrix.add_argument("--output-dir", type=Path, help="Experiment output directory")
    matrix.add_argument("--binary", type=Path, help="Solver binary path")
    matrix.add_argument("--candidate", help="Candidate name override")
    matrix.add_argument("--max-cases", type=int, help="Limit to first N enabled cases")
    matrix.add_argument("--case-timeout-sec", type=float, help="Override each case timeout")
    matrix.add_argument("--candidate-env", action="append", default=[], help="Candidate-only env override KEY=VALUE")
    matrix.add_argument("--gate-config", type=Path, default=Path("configs/gates/conservative.yaml"), help="Gate config .yaml using JSON-compatible syntax")
    matrix.add_argument("--protected-baseline-ref", help="Optional git baseline ref for protected-file check")
    matrix.add_argument("--protected-track", choices=["combined", "scheduler", "executor", "all", "strict"], help="Track policy passed to protected-file check")
    matrix.add_argument("--skip-protected-check", action="store_true", help="Skip protected-file checker when producing gate_report.md")
    matrix.set_defaults(func=cmd_matrix)

    compare = sub.add_parser("compare", help="Compute paired ratios/statistics from cases.csv")
    compare.add_argument("--cases-csv", type=Path, required=True, help="Experiment cases.csv path")
    compare.add_argument("--output", type=Path, help="Path for paired_summary.json")
    compare.add_argument("--update-cases", action="store_true", help="Rewrite cases.csv with computed ratio columns")
    compare.add_argument("--print-json", action="store_true", help="Print summary JSON")
    compare.set_defaults(func=cmd_compare)

    gate = sub.add_parser("gate", help="Evaluate an experiment against a gate config")
    gate.add_argument("--run-dir", type=Path, required=True, help="Experiment output directory")
    gate.add_argument("--config", type=Path, default=Path("configs/gates/conservative.yaml"), help="Gate config .yaml using JSON-compatible syntax")
    gate.add_argument("--protected-baseline-ref", help="Optional git baseline ref for protected-file check")
    gate.add_argument("--protected-track", choices=["combined", "scheduler", "executor", "all", "strict"], help="Track policy passed to protected-file check")
    gate.add_argument("--skip-protected-check", action="store_true", help="Skip protected-file checker invocation")
    gate.add_argument("--residuals", type=Path, help="Optional residual calibration JSON path; defaults to configs/gates/residuals.json")
    gate.add_argument("--print-json", action="store_true", help="Print gate summary JSON")
    gate.set_defaults(func=cmd_gate)

    report = sub.add_parser("report", help="Render an experiment report")
    report.add_argument("--run-dir", type=Path, required=True, help="Experiment output directory")
    report.add_argument("--output", type=Path, help="Optional markdown output path")
    report.set_defaults(func=cmd_report)

    new_candidate = sub.add_parser("new-candidate", help="Create a baseline-safe candidate config scaffold")
    new_candidate.add_argument("name", help="Candidate config name")
    new_candidate.add_argument("--output", type=Path, help="Output config path")
    new_candidate.add_argument("--force", action="store_true", help="Overwrite an existing file")
    new_candidate.set_defaults(func=cmd_new_candidate)

    record_online = sub.add_parser("record-online", help="Validate/list/add online calibration rows")
    record_online.add_argument("--log", type=Path, default=Path("experiments/online_results.csv"), help="Online results CSV path")
    record_online.add_argument("online_command", choices=["validate", "list", "add"], help="Online log operation")
    record_online.add_argument("--limit", type=int, help="For list: number of recent rows")
    record_online.add_argument("--date-utc", help="For add: UTC timestamp; defaults to now")
    record_online.add_argument("--submission-id", help="For add: optional submission/evaluation id")
    record_online.add_argument("--branch", help="For add")
    record_online.add_argument("--git-sha", help="For add")
    record_online.add_argument("--candidate", help="For add")
    record_online.add_argument("--enabled-modules", help="For add")
    record_online.add_argument("--local-gate", choices=["PASS_SUBMIT_CANDIDATE", "PASS_SUBMIT_PARITY_ONLY", "NO_SUBMIT"], help="For add")
    record_online.add_argument("--online-score", help="For add")
    record_online.add_argument("--instance-id", help="For add")
    record_online.add_argument("--online-tasks", help="For add")
    record_online.add_argument("--baseline-or-prev-tasks", help="For add")
    record_online.add_argument("--notes", default="", help="For add")
    record_online.set_defaults(func=cmd_record_online)

    calibrate = sub.add_parser("calibrate-residuals", help="Generate pessimistic local-to-online residual calibration")
    calibrate.add_argument("--run-dir", type=Path, action="append", required=True, help="Local paired experiment run directory; may be repeated")
    calibrate.add_argument("--online-log", type=Path, default=Path("experiments/online_results.csv"), help="Online calibration CSV")
    calibrate.add_argument("--output", type=Path, default=Path("configs/gates/residuals.json"), help="Residual JSON output path")
    calibrate.add_argument("--candidate", help="Only use local and online rows for this candidate")
    calibrate.add_argument("--aggregation", choices=["mean", "median", "min"], default="mean", help="How to aggregate residuals in the same bucket")
    calibrate.add_argument("--min-samples", type=int, default=1, help="Minimum online observations required to emit a bucket")
    calibrate.add_argument("--print-json", action="store_true", help="Print generated residual JSON")
    calibrate.set_defaults(func=cmd_calibrate_residuals)

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
