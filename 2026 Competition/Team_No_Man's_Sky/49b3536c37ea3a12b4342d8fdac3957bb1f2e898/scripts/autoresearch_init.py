#!/usr/bin/env python3

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path


RESULTS_HEADER = (
    "iter\thypothesis_id\tcommit\tstatus\tmetric_delta_pct\t"
    "worst_regression_pct\tcommand\tevidence\tresult\treason\tnext_check\n"
)

COMMON_FORBIDDEN_CHANGES = (
    "benchmark/evaluation code,"
    "map-type-specific planner dispatch without explicit user approval"
)

PROFILE_DEFAULTS = {
    "dense": {
        "editable_paths": "solution/src,solution/include",
        "forbidden_changes": COMMON_FORBIDDEN_CHANGES,
        "primary_command": "./scripts/run_remote.sh bench --scenario maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --threads 1 --parallel 1 --no-analyze",
        "confirmation_command": "not required for first screen",
        "metric": "finished tasks",
        "acceptance_threshold_pct": 1.0,
        "regression_guard_pct": 2.0,
    },
    "simple": {
        "editable_paths": "solution/src,solution/include",
        "forbidden_changes": COMMON_FORBIDDEN_CHANGES,
        "primary_command": "./scripts/run_remote.sh bench --scenario simple --threads 1 --parallel 1 --no-analyze",
        "confirmation_command": "not required for first screen",
        "metric": "finished tasks",
        "acceptance_threshold_pct": 1.0,
        "regression_guard_pct": 2.0,
    },
    "tunnel": {
        "editable_paths": "solution/src,solution/include",
        "forbidden_changes": COMMON_FORBIDDEN_CHANGES,
        "primary_command": "./scripts/run_remote.sh bench --scenario tunnel --threads 1 --parallel 1 --no-analyze",
        "confirmation_command": "not required for first screen",
        "metric": "finished tasks",
        "acceptance_threshold_pct": 1.0,
        "regression_guard_pct": 2.0,
    },
    "iron": {
        "editable_paths": "solution/src,solution/include",
        "forbidden_changes": COMMON_FORBIDDEN_CHANGES,
        "primary_command": "./scripts/run_remote.sh bench --scenario iron --threads 1 --parallel 1 --no-analyze",
        "confirmation_command": "not required for first screen",
        "metric": "finished tasks",
        "acceptance_threshold_pct": 1.0,
        "regression_guard_pct": 2.0,
    },
}


def git_output(args: list[str]) -> str:
    proc = subprocess.run(args, capture_output=True, text=True, check=False)
    if proc.returncode != 0:
        return ""
    return proc.stdout.strip()


def default_branch() -> str:
    return git_output(["git", "branch", "--show-current"]) or "unknown"


def default_commit() -> str:
    return git_output(["git", "rev-parse", "--short", "HEAD"]) or "unknown"


def split_csv(raw: str) -> list[str]:
    return [item.strip() for item in raw.split(",") if item.strip()]


def render_list(items: list[str]) -> str:
    if not items:
        return "none"
    return ", ".join(items)


def render_manifest(args: argparse.Namespace) -> str:
    wiki_pages = split_csv(args.wiki_pages)
    negative_hypotheses = split_csv(args.negative_hypotheses_checked)
    editable_paths = split_csv(args.editable_paths)
    forbidden_changes = split_csv(args.forbidden_changes)

    return f"""# Autoresearch Run {args.tag}

- Mode: {args.mode}
- User focus: {args.focus}
- Profile: {args.profile}
- Branch: {args.branch}
- Base commit: {args.base_commit}
- Editable paths: {render_list(editable_paths)}
- Forbidden changes: {render_list(forbidden_changes)}
- Primary benchmark command: {args.primary_command}
- Confirmation benchmark command: {args.confirmation_command}
- Primary metric: {args.metric}
- Acceptance threshold: {args.acceptance_threshold_pct:+.2f}%
- Regression guard: {args.regression_guard_pct:.2f}%
- Wiki pages read: {render_list(wiki_pages)}
- Negative hypotheses checked: {render_list(negative_hypotheses)}
"""


def apply_profile_defaults(args: argparse.Namespace) -> argparse.Namespace:
    profile = PROFILE_DEFAULTS[args.profile]
    for key, value in profile.items():
        if getattr(args, key) is None:
            setattr(args, key, value)
    return args


def write_new(path: Path, content: str, force: bool) -> None:
    if path.exists() and not force:
        raise FileExistsError(f"{path} already exists; pass --force to overwrite")
    path.write_text(content, encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="Initialize an autoresearch run ledger.")
    parser.add_argument("tag", help="Run tag, e.g. jun8-epibtx-narrow.")
    parser.add_argument("--mode", default="Directed")
    parser.add_argument("--focus", required=True)
    parser.add_argument(
        "--profile",
        choices=sorted(PROFILE_DEFAULTS),
        default="dense",
        help="Default benchmark/editing profile. Individual flags can override it.",
    )
    parser.add_argument("--branch", default=default_branch())
    parser.add_argument("--base-commit", default=default_commit())
    parser.add_argument(
        "--editable-paths",
        default=None,
        help="Comma-separated paths the run may edit.",
    )
    parser.add_argument(
        "--forbidden-changes",
        default=None,
        help="Comma-separated forbidden change classes.",
    )
    parser.add_argument(
        "--primary-command",
        default=None,
        help="Primary remote benchmark command.",
    )
    parser.add_argument(
        "--confirmation-command",
        default=None,
        help="Confirmation command for keep candidates.",
    )
    parser.add_argument("--metric", default=None)
    parser.add_argument("--acceptance-threshold-pct", type=float, default=None)
    parser.add_argument("--regression-guard-pct", type=float, default=None)
    parser.add_argument(
        "--wiki-pages",
        default="wiki/README.md,wiki/PROTOCOL.md,wiki/experiments/negative_results.md",
        help="Comma-separated wiki pages read before the run.",
    )
    parser.add_argument(
        "--negative-hypotheses-checked",
        default="wiki/experiments/negative_results.md",
        help="Comma-separated negative-result sources checked.",
    )
    parser.add_argument("--force", action="store_true")
    args = apply_profile_defaults(parser.parse_args())

    run_dir = Path("autoresearch") / "runs" / args.tag
    try:
        run_dir.mkdir(parents=True, exist_ok=args.force)
        write_new(run_dir / "run_manifest.md", render_manifest(args), args.force)
        write_new(run_dir / "results.tsv", RESULTS_HEADER, args.force)
    except FileExistsError as ex:
        print(f"autoresearch_init: {ex}", file=sys.stderr)
        return 1

    print(f"created {run_dir}")
    print(f"profile: {args.profile}")
    print(f"validate with: python3 scripts/autoresearch_validate.py {run_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
