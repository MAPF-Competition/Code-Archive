import csv
import json
import tempfile
import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from gate import evaluate_run  # noqa: E402
from paired_stats import compute_from_cases  # noqa: E402

FIELDS = [
    "case_id", "domain", "public", "input", "baseline_exit_code", "candidate_exit_code",
    "baseline_timeout", "candidate_timeout", "baseline_parse_success", "candidate_parse_success",
    "baseline_tasks", "candidate_tasks", "delta", "ratio", "log_ratio",
    "baseline_wall_time_sec", "candidate_wall_time_sec", "runtime_ratio",
    "baseline_result_json", "candidate_result_json",
]


def write_cases(path, rows):
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        for row in rows:
            base = {key: "" for key in FIELDS}
            base.update(row)
            writer.writerow(base)


class PairedStatsGateTest(unittest.TestCase):
    def test_paired_stats_ratio_delta_log_and_runtime(self):
        with tempfile.TemporaryDirectory() as tmp:
            cases = Path(tmp) / "cases.csv"
            write_cases(cases, [{
                "case_id": "maze_40",
                "input": "example_problems/maze.domain/maze-example_40.json",
                "public": "true",
                "baseline_timeout": "false",
                "candidate_timeout": "false",
                "baseline_parse_success": "true",
                "candidate_parse_success": "true",
                "baseline_tasks": "10",
                "candidate_tasks": "11",
                "baseline_wall_time_sec": "2.0",
                "candidate_wall_time_sec": "2.2",
            }])
            summary = compute_from_cases(cases, Path(tmp) / "paired_summary.json", update_cases=True)
            with cases.open(encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(rows[0]["domain"], "maze")
            self.assertEqual(rows[0]["delta"], "1")
            self.assertAlmostEqual(float(rows[0]["ratio"]), 1.1)
            self.assertAlmostEqual(float(rows[0]["runtime_ratio"]), 1.1)
            self.assertEqual(summary["valid_pair_count"], 1)

    def test_zero_baseline_uses_max_one_denominator(self):
        with tempfile.TemporaryDirectory() as tmp:
            cases = Path(tmp) / "cases.csv"
            write_cases(cases, [{
                "case_id": "zero_baseline",
                "public": "true",
                "baseline_timeout": "false",
                "candidate_timeout": "false",
                "baseline_parse_success": "true",
                "candidate_parse_success": "true",
                "baseline_tasks": "0",
                "candidate_tasks": "2",
                "baseline_wall_time_sec": "1.0",
                "candidate_wall_time_sec": "1.0",
            }])
            compute_from_cases(cases, Path(tmp) / "paired_summary.json", update_cases=True)
            with cases.open(encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            self.assertAlmostEqual(float(rows[0]["ratio"]), 2.0)

    def test_gate_fails_timeout_and_invalid_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_dir = root / "run"
            run_dir.mkdir()
            (run_dir / "metadata.json").write_text(json.dumps({"candidate": "sample"}), encoding="utf-8")
            write_cases(run_dir / "cases.csv", [
                {
                    "case_id": "timeout_case",
                    "public": "true",
                    "baseline_timeout": "false",
                    "candidate_timeout": "true",
                    "baseline_parse_success": "true",
                    "candidate_parse_success": "false",
                    "baseline_tasks": "10",
                    "candidate_tasks": "",
                    "baseline_wall_time_sec": "1.0",
                    "candidate_wall_time_sec": "2.0",
                }
            ])
            gate_cfg = root / "gate.yaml"
            gate_cfg.write_text(json.dumps({
                "hard_fail": {
                    "timeout": True,
                    "invalid_output": True,
                    "any_public_case_ratio_below": 0.995,
                    "worst_domain_mean_ratio_below": 0.998,
                    "cvar10_ratio_below": 0.997,
                    "runtime_p95_ratio_above": 1.05,
                    "protected_file_check_unavailable": False
                },
                "soft_pass": {}
            }), encoding="utf-8")
            ok, summary, report = evaluate_run(run_dir, gate_cfg, skip_protected_check=True)
            self.assertFalse(ok)
            self.assertTrue(any("timeout" in item for item in summary["failures"]))
            self.assertTrue(any("invalid output" in item for item in summary["failures"]))
            self.assertEqual(summary["submission_status"], "NO_SUBMIT")
            self.assertIn("Hard gate result: FAIL", report)


    def test_gate_candidate_submission_status_passes_when_soft_evidence_passes(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_dir = root / "run"
            run_dir.mkdir()
            (run_dir / "metadata.json").write_text(json.dumps({"candidate": "scheduler_fast_v1"}), encoding="utf-8")
            write_cases(run_dir / "cases.csv", [{
                "case_id": "maze_40",
                "domain": "maze",
                "public": "true",
                "baseline_timeout": "false",
                "candidate_timeout": "false",
                "baseline_parse_success": "true",
                "candidate_parse_success": "true",
                "baseline_tasks": "100",
                "candidate_tasks": "102",
                "baseline_wall_time_sec": "1.0",
                "candidate_wall_time_sec": "1.0",
            }])
            gate_cfg = root / "gate.yaml"
            gate_cfg.write_text(json.dumps({
                "hard_fail": {
                    "any_public_case_ratio_below": 0.995,
                    "worst_domain_mean_ratio_below": 0.998,
                    "cvar10_ratio_below": 0.997,
                    "runtime_p95_ratio_above": 1.05,
                    "protected_file_check_unavailable": False
                },
                "soft_pass": {
                    "mean_ratio_above": 1.003,
                    "median_ratio_above": 1.001
                }
            }), encoding="utf-8")
            residuals = root / "residuals.json"
            residuals.write_text(json.dumps({"default_residual": 0.0, "buckets": []}), encoding="utf-8")
            ok, summary, report = evaluate_run(run_dir, gate_cfg, skip_protected_check=True, residuals_path=residuals)
            self.assertTrue(ok)
            self.assertEqual(summary["submission_status"], "PASS_SUBMIT_CANDIDATE")
            self.assertIn("Submission decision: PASS_SUBMIT_CANDIDATE", report)

    def test_gate_parity_status_even_when_ratios_are_good(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_dir = root / "run"
            run_dir.mkdir()
            (run_dir / "metadata.json").write_text(json.dumps({"candidate": "baseline_parity"}), encoding="utf-8")
            write_cases(run_dir / "cases.csv", [{
                "case_id": "maze_40",
                "domain": "maze",
                "public": "true",
                "baseline_timeout": "false",
                "candidate_timeout": "false",
                "baseline_parse_success": "true",
                "candidate_parse_success": "true",
                "baseline_tasks": "100",
                "candidate_tasks": "102",
                "baseline_wall_time_sec": "1.0",
                "candidate_wall_time_sec": "1.0",
            }])
            gate_cfg = root / "gate.yaml"
            gate_cfg.write_text(json.dumps({"hard_fail": {}, "soft_pass": {}}), encoding="utf-8")
            residuals = root / "residuals.json"
            residuals.write_text(json.dumps({"default_residual": 0.0, "buckets": []}), encoding="utf-8")
            ok, summary, _ = evaluate_run(run_dir, gate_cfg, skip_protected_check=True, residuals_path=residuals)
            self.assertTrue(ok)
            self.assertEqual(summary["submission_status"], "PASS_SUBMIT_PARITY_ONLY")

    def test_negative_residual_can_block_candidate_submission(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run_dir = root / "run"
            run_dir.mkdir()
            (run_dir / "metadata.json").write_text(json.dumps({"candidate": "scheduler_fast_v1"}), encoding="utf-8")
            write_cases(run_dir / "cases.csv", [{
                "case_id": "maze_40",
                "domain": "maze",
                "public": "true",
                "baseline_timeout": "false",
                "candidate_timeout": "false",
                "baseline_parse_success": "true",
                "candidate_parse_success": "true",
                "baseline_tasks": "100",
                "candidate_tasks": "102",
                "baseline_wall_time_sec": "1.0",
                "candidate_wall_time_sec": "1.0",
            }])
            gate_cfg = root / "gate.yaml"
            gate_cfg.write_text(json.dumps({
                "hard_fail": {
                    "any_public_case_ratio_below": 0.995,
                    "worst_domain_mean_ratio_below": 0.998,
                    "cvar10_ratio_below": 0.997,
                    "runtime_p95_ratio_above": 1.05
                },
                "soft_pass": {
                    "mean_ratio_above": 1.003,
                    "median_ratio_above": 1.001
                }
            }), encoding="utf-8")
            residuals = root / "residuals.json"
            residuals.write_text(json.dumps({"buckets": [{"key": "domain:maze", "residual": -0.05}]}), encoding="utf-8")
            ok, summary, report = evaluate_run(run_dir, gate_cfg, skip_protected_check=True, residuals_path=residuals)
            self.assertFalse(ok)
            self.assertEqual(summary["submission_status"], "NO_SUBMIT")
            self.assertLess(summary["residual_adjustment"]["adjusted_min_ratio"], 0.995)
            self.assertIn("residual-adjusted", " ".join(summary["failures"]))
            self.assertIn("Submission decision: NO_SUBMIT", report)


if __name__ == "__main__":
    unittest.main()
