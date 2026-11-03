import csv
import json
import tempfile
import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from calibrate_residuals import build_calibration  # noqa: E402


CASE_FIELDS = [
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

ONLINE_FIELDS = [
    "date_utc",
    "submission_id",
    "branch",
    "git_sha",
    "candidate",
    "enabled_modules",
    "local_gate",
    "online_score",
    "instance_id",
    "online_tasks",
    "baseline_or_prev_tasks",
    "ratio",
    "notes",
]


def write_cases(path, rows):
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=CASE_FIELDS)
        writer.writeheader()
        for row in rows:
            base = {key: "" for key in CASE_FIELDS}
            base.update(
                {
                    "public": "true",
                    "baseline_timeout": "false",
                    "candidate_timeout": "false",
                    "baseline_parse_success": "true",
                    "candidate_parse_success": "true",
                    "baseline_wall_time_sec": "1.0",
                    "candidate_wall_time_sec": "1.0",
                }
            )
            base.update(row)
            writer.writerow(base)


def write_online(path, rows):
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=ONLINE_FIELDS)
        writer.writeheader()
        for row in rows:
            base = {key: "" for key in ONLINE_FIELDS}
            base.update(
                {
                    "date_utc": "2026-06-23T00:00:00Z",
                    "branch": "candidate",
                    "git_sha": "abc123",
                    "candidate": "scheduler_fast_v1",
                    "enabled_modules": "scheduler_fast_v1",
                    "local_gate": "PASS_SUBMIT_CANDIDATE",
                    "online_score": "N/A",
                }
            )
            base.update(row)
            writer.writerow(base)


class CalibrateResidualsTest(unittest.TestCase):
    def test_domain_residual_uses_online_minus_local_expected_and_ignores_positive(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_dir = root / "run"
            run_dir.mkdir()
            (run_dir / "metadata.json").write_text(json.dumps({"candidate": "scheduler_fast_v1"}), encoding="utf-8")
            write_cases(
                run_dir / "cases.csv",
                [
                    {
                        "case_id": "city_600",
                        "domain": "city",
                        "input": "example_problems/city.domain/bos-example_600.json",
                        "baseline_tasks": "100",
                        "candidate_tasks": "105",
                    },
                    {
                        "case_id": "random_400",
                        "domain": "random",
                        "input": "example_problems/random.domain/random-example_400.json",
                        "baseline_tasks": "100",
                        "candidate_tasks": "100",
                    },
                ],
            )
            online = root / "online_results.csv"
            write_online(
                online,
                [
                    {
                        "instance_id": "MR24-CITY-01",
                        "online_tasks": "100",
                        "baseline_or_prev_tasks": "100",
                        "ratio": "1.000000",
                    },
                    {
                        "instance_id": "MR24-RANDOM-01",
                        "online_tasks": "110",
                        "baseline_or_prev_tasks": "100",
                        "ratio": "1.100000",
                    },
                ],
            )

            data = build_calibration([run_dir], online, candidate="scheduler_fast_v1")
            buckets = {bucket["key"]: bucket for bucket in data["buckets"]}

            self.assertAlmostEqual(buckets["domain:city"]["residual"], -0.05)
            self.assertEqual(buckets["domain:city"]["samples"], 1)
            self.assertAlmostEqual(buckets["domain:random"]["residual"], 0.0)
            self.assertEqual(data["calibration_model"]["observations_used"], 2)


if __name__ == "__main__":
    unittest.main()

