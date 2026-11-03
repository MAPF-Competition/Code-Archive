#!/usr/bin/env python3
"""Block online submissions that match already-failed candidate patterns."""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import Any

from experiment_common import ConfigError, load_json_yaml, repo_root


FAILED_SCHEDULER_FAST = (
    "scheduler_fast_v1 has failed repeated online probes: broad guard, city/random, "
    "random-only repeat, and random cost-safe."
)
FAILED_TIME_BUDGET_CAP = (
    "time_budget_v1 scheduler caps at 10 ms or lower starved default scheduler "
    "assignments online; v5 scored 2.580 versus the 4.206 anchor."
)


def _string_literal(pattern: str, text: str) -> str | None:
    match = re.search(pattern, text, flags=re.MULTILINE)
    return match.group(1).strip().lower() if match else None


def _default_env_string(name: str, text: str) -> str | None:
    pattern = rf'env_string\(\s*"{re.escape(name)}"\s*,\s*"([^"]*)"\s*\)'
    return _string_literal(pattern, text)


def _branch_const(name: str, text: str) -> str | None:
    pattern = rf'{re.escape(name)}\s*=\s*"([^"]*)"\s*;'
    return _string_literal(pattern, text)


def _parse_cap(value: Any) -> int | None:
    if value is None:
        return None
    raw = str(value).strip().lower()
    if not raw:
        return None
    match = re.match(r"^(\d+)\s*ms?$", raw)
    if match:
        return int(match.group(1))
    try:
        return int(raw)
    except ValueError:
        return None


def _time_budget_cap(env: dict[str, str]) -> int | None:
    for key in ("LORR_TIME_BUDGET_MS", "LORR_TIME_BUDGET_SCHED_MS", "LORR_TIME_BUDGET_VARIANT"):
        cap = _parse_cap(env.get(key))
        if cap is not None:
            return cap
    return None


def risk_for_env(env: dict[str, str], label: str) -> list[str]:
    risks: list[str] = []
    candidate = env.get("LORR_CANDIDATE", "").strip().lower()
    if candidate == "scheduler_fast_v1":
        risks.append(f"{label}: {FAILED_SCHEDULER_FAST}")
    if candidate == "time_budget_v1":
        cap = _time_budget_cap(env)
        if cap is not None and cap <= 10:
            risks.append(f"{label}: {FAILED_TIME_BUDGET_CAP} Observed cap: {cap} ms.")
    return risks


def runtime_default_env(root: Path) -> dict[str, str]:
    config_path = root / "src" / "CandidateConfig.cpp"
    text = config_path.read_text(encoding="utf-8", errors="replace")
    candidate = _branch_const("kBranchDefaultCandidate", text)
    if candidate is None:
        candidate = _default_env_string("LORR_CANDIDATE", text) or "baseline"

    env = {"LORR_CANDIDATE": candidate}
    if candidate == "time_budget_v1":
        variant = _branch_const("kBranchDefaultTimeBudgetVariant", text)
        if variant is None:
            variant = _default_env_string("LORR_TIME_BUDGET_VARIANT", text)
        if variant:
            env["LORR_TIME_BUDGET_VARIANT"] = variant
        cap = _default_env_string("LORR_TIME_BUDGET_MS", text)
        if cap:
            env["LORR_TIME_BUDGET_MS"] = cap
        sched_cap = _default_env_string("LORR_TIME_BUDGET_SCHED_MS", text)
        if sched_cap:
            env["LORR_TIME_BUDGET_SCHED_MS"] = sched_cap
    return env


def envs_from_candidate_config(path: Path) -> list[tuple[str, dict[str, str]]]:
    data = load_json_yaml(path)
    envs: list[tuple[str, dict[str, str]]] = []
    for group_name in ("variants", "variant_parameters"):
        group = data.get(group_name, {})
        if not isinstance(group, dict):
            continue
        for name, variant in group.items():
            if not isinstance(variant, dict):
                continue
            env = variant.get("env", {})
            if isinstance(env, dict):
                envs.append((f"{path}:{group_name}.{name}", {str(k): str(v) for k, v in env.items()}))
    return envs


def collect_risks(root: Path, candidate_configs: list[Path]) -> list[str]:
    risks = risk_for_env(runtime_default_env(root), "runtime default")
    for config in candidate_configs:
        for label, env in envs_from_candidate_config(config):
            risks.extend(risk_for_env(env, label))
    return risks


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Block online submissions matching known failed LoRR candidates.")
    parser.add_argument("--root", type=Path, default=None, help="Repository root; defaults to git root")
    parser.add_argument(
        "--candidate-config",
        type=Path,
        action="append",
        default=[],
        help="Optional candidate config file to check before submitting that config",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    root = args.root.resolve() if args.root else repo_root().resolve()
    configs = [(path if path.is_absolute() else root / path).resolve() for path in args.candidate_config]
    try:
        risks = collect_risks(root, configs)
    except (OSError, ConfigError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    if risks:
        for risk in risks:
            print(f"BLOCK: {risk}", file=sys.stderr)
        return 1
    checked = ["runtime default", *[str(path) for path in configs]]
    print("OK: no known failed online candidate pattern detected in " + ", ".join(checked))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
