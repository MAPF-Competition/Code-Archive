#!/usr/bin/env python3
"""Run one LoRR case and capture a structured result."""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import time
from pathlib import Path
from typing import Any

from experiment_common import command_env, env_from_pairs, merge_env, tail_text, utc_now_iso, write_json
from parse_result import parse_result_file


def run_case(
    binary: Path,
    input_json: Path,
    output_json: Path,
    timeout_sec: float,
    env_overrides: dict[str, str] | None = None,
    result_json: Path | None = None,
    case_id: str | None = None,
    variant: str | None = None,
    extra_args: list[str] | None = None,
) -> dict[str, Any]:
    output_json.parent.mkdir(parents=True, exist_ok=True)
    if result_json is None:
        result_json = output_json.with_suffix(output_json.suffix + ".run.json")

    command = [str(binary), "--inputFile", str(input_json), "-o", str(output_json)]
    if extra_args:
        command.extend(extra_args)

    started = utc_now_iso()
    start = time.monotonic()
    timeout = False
    exit_code: int | None = None
    stdout = ""
    stderr = ""
    run_error: str | None = None

    try:
        proc = subprocess.run(
            command,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            env=command_env(env_overrides),
            timeout=timeout_sec,
            check=False,
        )
        exit_code = proc.returncode
        stdout = proc.stdout or ""
        stderr = proc.stderr or ""
    except subprocess.TimeoutExpired as exc:
        timeout = True
        exit_code = None
        stdout = tail_text(exc.stdout)
        stderr = tail_text(exc.stderr)
        run_error = f"timeout after {timeout_sec} seconds"
    except OSError as exc:
        exit_code = None
        run_error = f"failed to execute binary: {exc}"

    wall_time = time.monotonic() - start
    ended = utc_now_iso()
    parse = parse_result_file(output_json) if (not timeout and output_json.exists()) else {
        "output_path": str(output_json),
        "parse_success": False,
        "completed_tasks": None,
        "source_path": None,
        "error": "run timed out" if timeout else "output file not produced",
    }

    result: dict[str, Any] = {
        "case_id": case_id,
        "variant": variant,
        "binary": str(binary),
        "input": str(input_json),
        "output_path": str(output_json),
        "result_json": str(result_json),
        "command": command,
        "timeout_sec": timeout_sec,
        "timeout": timeout,
        "exit_code": exit_code,
        "wall_time_sec": wall_time,
        "started_utc": started,
        "ended_utc": ended,
        "env_overrides": dict(env_overrides or {}),
        "stdout_tail": tail_text(stdout),
        "stderr_tail": tail_text(stderr),
        "run_error": run_error,
        "parse_success": bool(parse.get("parse_success")),
        "completed_tasks": parse.get("completed_tasks"),
        "parse_source_path": parse.get("source_path"),
        "parse_error": parse.get("error"),
    }
    write_json(result_json, result)
    return result


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Run one LoRR input case and capture structured metadata.")
    parser.add_argument("--binary", type=Path, required=True, help="Path to the LoRR executable, usually ./build/lifelong")
    parser.add_argument("--input", "--input-json", dest="input_json", type=Path, required=True, help="Input problem JSON")
    parser.add_argument("--output", type=Path, required=True, help="Output JSON path passed to the LoRR binary")
    parser.add_argument("--timeout", "--timeout-sec", dest="timeout_sec", type=float, default=900.0, help="Wall-clock timeout in seconds")
    parser.add_argument("--env", action="append", default=[], help="Variant environment override as KEY=VALUE; may be repeated")
    parser.add_argument("--result-json", type=Path, help="Structured run result JSON path")
    parser.add_argument("--case-id", help="Optional case identifier")
    parser.add_argument("--variant", help="Optional variant label, e.g. baseline or candidate")
    parser.add_argument("--extra-arg", action="append", default=[], help="Extra argument appended to the solver command; may be repeated")
    parser.add_argument("--print-json", action="store_true", help="Print structured result JSON to stdout")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    env = env_from_pairs(args.env)
    result = run_case(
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
        print(json.dumps(result, indent=2, sort_keys=True))
    if result["timeout"] or result["exit_code"] not in (0, None) or not result["parse_success"]:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
