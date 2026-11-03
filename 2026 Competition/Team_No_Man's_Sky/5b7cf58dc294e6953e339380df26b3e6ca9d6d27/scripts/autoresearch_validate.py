#!/usr/bin/env python3

from __future__ import annotations

import argparse
import csv
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path


REQUIRED_MANIFEST_FIELDS = (
    "Mode",
    "User focus",
    "Profile",
    "Branch",
    "Base commit",
    "Editable paths",
    "Forbidden changes",
    "Primary benchmark command",
    "Confirmation benchmark command",
    "Primary metric",
    "Acceptance threshold",
    "Regression guard",
    "Wiki pages read",
    "Negative hypotheses checked",
)

RESULTS_COLUMNS = (
    "iter",
    "hypothesis_id",
    "commit",
    "status",
    "metric_delta_pct",
    "worst_regression_pct",
    "command",
    "evidence",
    "result",
    "reason",
    "next_check",
)

ALLOWED_STATUSES = {
    "keep",
    "discard",
    "crash",
    "inconclusive",
    "skipped",
}


@dataclass
class Report:
    errors: list[str]
    warnings: list[str]

    def error(self, message: str) -> None:
        self.errors.append(message)

    def warn(self, message: str) -> None:
        self.warnings.append(message)


def parse_number(raw: str) -> float | None:
    text = raw.strip()
    if not text or text.lower() == "n/a":
        return None
    try:
        return float(text)
    except ValueError:
        return None


def read_text(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def validate_manifest(run_dir: Path, report: Report) -> None:
    manifest = run_dir / "run_manifest.md"
    if not manifest.exists():
        report.error(f"missing manifest: {manifest}")
        return

    text = read_text(manifest)
    for field in REQUIRED_MANIFEST_FIELDS:
        prefix = f"- {field}:"
        if prefix not in text:
            report.error(f"manifest missing field `{prefix}`")

    if "./scripts/run_remote.sh" not in text:
        report.warn("manifest does not mention `./scripts/run_remote.sh`")


def validate_results(run_dir: Path, report: Report) -> list[dict[str, str]]:
    results = run_dir / "results.tsv"
    if not results.exists():
        report.error(f"missing results TSV: {results}")
        return []

    with results.open("r", encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle, delimiter="\t")
        if reader.fieldnames != list(RESULTS_COLUMNS):
            report.error(
                "results.tsv header mismatch: "
                f"expected {list(RESULTS_COLUMNS)}, got {reader.fieldnames}"
            )
            return []
        rows = list(reader)

    seen_iters: set[str] = set()
    seen_hypotheses: set[str] = set()
    for index, row in enumerate(rows, start=2):
        row_id = f"results.tsv:{index}"
        iteration = row["iter"].strip()
        hypothesis_id = row["hypothesis_id"].strip()
        status = row["status"].strip()

        if not iteration:
            report.error(f"{row_id}: empty iter")
        elif iteration in seen_iters:
            report.warn(f"{row_id}: duplicate iter `{iteration}`")
        seen_iters.add(iteration)

        if not hypothesis_id:
            report.error(f"{row_id}: empty hypothesis_id")
        seen_hypotheses.add(hypothesis_id)

        if status not in ALLOWED_STATUSES:
            report.error(f"{row_id}: unknown status `{status}`")

        if not row["command"].strip():
            report.error(f"{row_id}: empty command")
        if not row["result"].strip():
            report.error(f"{row_id}: empty result")
        if not row["reason"].strip():
            report.error(f"{row_id}: empty reason")

        if status == "keep" and not row["commit"].strip():
            report.error(f"{row_id}: keep row has empty commit")

        for column in ("metric_delta_pct", "worst_regression_pct"):
            if row[column].strip() and parse_number(row[column]) is None:
                report.error(f"{row_id}: `{column}` is not numeric or n/a")

    if len(seen_hypotheses) < len(rows):
        report.warn("results.tsv has repeated hypothesis_id values; use repeats only for explicit rechecks")

    return rows


def check_gitignore(run_dir: Path, report: Report) -> None:
    results = run_dir / "results.tsv"
    if not results.exists():
        return
    proc = subprocess.run(
        ["git", "check-ignore", "-q", str(results)],
        cwd=Path.cwd(),
        check=False,
    )
    if proc.returncode != 0:
        report.warn(f"{results} is not ignored by git")


def validate_wiki_sync(repo: Path, run_dir: Path, rows: list[dict[str, str]], report: Report) -> None:
    if not rows:
        return

    tag = run_dir.name
    log_path = repo / "wiki" / "log.md"
    negative_path = repo / "wiki" / "experiments" / "negative_results.md"
    sources_dir = repo / "wiki" / "sources" / "bench" / tag

    log_text = read_text(log_path) if log_path.exists() else ""
    negative_text = read_text(negative_path) if negative_path.exists() else ""

    kept_rows = [row for row in rows if row["status"].strip() == "keep"]
    rejected_rows = [
        row for row in rows
        if row["status"].strip() in {"discard", "crash", "inconclusive"}
    ]

    if kept_rows:
        if tag not in log_text and not sources_dir.exists():
            report.warn(
                "kept rows exist, but wiki/log.md does not mention the tag "
                f"and {sources_dir} does not exist"
            )
        for row in kept_rows:
            evidence = row["evidence"].strip()
            if evidence and not (repo / evidence).exists() and not evidence.startswith(("http://", "https://")):
                report.warn(f"kept row evidence path is not present: {evidence}")

    for row in rejected_rows:
        hypothesis_id = row["hypothesis_id"].strip()
        if hypothesis_id and hypothesis_id not in negative_text:
            report.warn(
                f"rejected hypothesis `{hypothesis_id}` is not mentioned in "
                "wiki/experiments/negative_results.md"
            )


def print_report(report: Report, strict: bool) -> int:
    for warning in report.warnings:
        print(f"warning: {warning}", file=sys.stderr)
    for error in report.errors:
        print(f"error: {error}", file=sys.stderr)

    if report.errors:
        return 1
    if strict and report.warnings:
        return 1
    print("autoresearch_validate: OK")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Validate an autoresearch run ledger.")
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--strict", action="store_true", help="Treat warnings as failures.")
    args = parser.parse_args()

    repo = Path.cwd()
    run_dir = args.run_dir
    report = Report(errors=[], warnings=[])

    if not run_dir.exists():
        report.error(f"run directory does not exist: {run_dir}")
        return print_report(report, args.strict)
    if not run_dir.is_dir():
        report.error(f"run path is not a directory: {run_dir}")
        return print_report(report, args.strict)

    validate_manifest(run_dir, report)
    rows = validate_results(run_dir, report)
    check_gitignore(run_dir, report)
    validate_wiki_sync(repo, run_dir, rows, report)
    return print_report(report, args.strict)


if __name__ == "__main__":
    raise SystemExit(main())
