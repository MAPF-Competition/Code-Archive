#!/usr/bin/env python3
"""E2E tests for the framework-free A0 race report CLI."""

from __future__ import annotations

from pathlib import Path
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "tools" / "nmsdp26" / "a0_race_report.cpp"
CALIBRATION_FUTURES = (10, 11, 12, 13)
HOLDOUT_FUTURES = (20, 21, 22, 23, 24, 25, 26, 27)
BOUNDARY_DIGEST = 123456789


def cohort_rows() -> tuple[str, ...]:
    generated = tuple(
        f"{cohort_id}\t{cohort_id - 1}\tgenerated\t"
        f"{1000 - cohort_id}\t{cohort_id - 1}"
        for cohort_id in range(1, 31)
    )
    return (
        "0\t256\tproduction\t0\t-1",
        *generated,
        "31\t239\tnegative\t-999\t239",
    )


def task_count(cohort_id: int) -> int:
    if cohort_id == 1:
        return 102
    if cohort_id == 31:
        return 98
    return 100


def outcome_rows(mismatched_boundary: bool = False) -> tuple[str, ...]:
    return tuple(
        "\t".join(
            (
                str(cohort_id), str(future_id), str(task_count(cohort_id)),
                str(task_count(cohort_id) * 10), "1", "1",
                str(BOUNDARY_DIGEST + int(
                    mismatched_boundary and cohort_id == 31
                    and future_id == CALIBRATION_FUTURES[-1]
                )),
                "256" if cohort_id == 0 else (
                    "239" if cohort_id == 31 else str(cohort_id - 1)
                ),
                str(9000 + cohort_id),
                "0" if cohort_id == 0 else str(1000 - cohort_id),
                "-1" if cohort_id == 0 else str(
                    239 if cohort_id == 31 else cohort_id - 1
                ),
                "1000",
            )
        )
        for cohort_id in range(32)
        for future_id in CALIBRATION_FUTURES
    )


def run_report(binary: Path, cohort: Path, outcomes: Path,
               report: Path, holdout: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        (
            str(binary), "--cohort", str(cohort), "--outcomes", str(outcomes),
            "--calibration-futures",
            ",".join(str(value) for value in CALIBRATION_FUTURES),
            "--holdout-futures",
            ",".join(str(value) for value in HOLDOUT_FUTURES),
            "--report-out", str(report),
            "--holdout-cohort-out", str(holdout),
        ), capture_output=True, text=True, check=False,
    )


def compile_report(binary: Path) -> None:
    compiled = subprocess.run(
        ("c++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-pedantic",
         str(SOURCE), "-o", str(binary)),
        capture_output=True, text=True, check=False,
    )
    assert compiled.returncode == 0, compiled.stderr


def test_report_calls_a0_core_and_rejects_mixed_boundaries() -> None:
    with tempfile.TemporaryDirectory() as raw_directory:
        directory = Path(raw_directory)
        binary = directory / "a0_race_report"
        compile_report(binary)
        cohort = directory / "cohort.tsv"
        outcomes = directory / "outcomes.tsv"
        cohort.write_text("\n".join(cohort_rows()) + "\n")
        outcomes.write_text("\n".join(outcome_rows()) + "\n")
        report = directory / "report.tsv"
        holdout = directory / "holdout.tsv"
        valid = run_report(binary, cohort, outcomes, report, holdout)
        assert valid.returncode == 0, valid.stderr
        report_lines = report.read_text().splitlines()
        assert "meta\tvalid\t1" in report_lines
        assert "meta\thindsight_task_uplift\t8" in report_lines
        assert "meta\tbest_fixed_cohort_id\t1" in report_lines
        holdout_lines = holdout.read_text().splitlines()
        assert len(holdout_lines) == 8
        assert cohort_rows()[0] in holdout_lines
        assert cohort_rows()[1] in holdout_lines
        assert cohort_rows()[31] in holdout_lines

        mixed = directory / "mixed.tsv"
        mixed.write_text("\n".join(outcome_rows(True)) + "\n")
        rejected_report = directory / "rejected-report.tsv"
        rejected_holdout = directory / "rejected-holdout.tsv"
        invalid = run_report(binary, cohort, mixed, rejected_report,
                             rejected_holdout)
        assert invalid.returncode != 0
        assert "invalid calibration matrix" in invalid.stderr
        assert not rejected_report.exists()
        assert not rejected_holdout.exists()


if __name__ == "__main__":
    test_report_calls_a0_core_and_rejects_mixed_boundaries()
    print("a0_race_report_test: OK")
