import tempfile
import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from pre_submit_risk_check import collect_risks, main  # noqa: E402


BASELINE_CONFIG = """
CandidateConfig load_candidate_config_from_env()
{
    CandidateConfig config;
    config.raw_candidate = lower_copy(env_string("LORR_CANDIDATE", "baseline"));
    return config;
}
"""


TIME_BUDGET_5MS_DEFAULT = """
constexpr const char* kBranchDefaultCandidate = "time_budget_v1";
constexpr const char* kBranchDefaultTimeBudgetVariant = "5ms";
CandidateConfig load_candidate_config_from_env()
{
    CandidateConfig config;
    const char* raw_candidate_env = std::getenv("LORR_CANDIDATE");
    config.raw_candidate = lower_copy(raw_candidate_env ? std::string(raw_candidate_env) : std::string(kBranchDefaultCandidate));
    return config;
}
"""


SCHEDULER_FAST_DEFAULT = """
constexpr const char* kBranchDefaultCandidate = "scheduler_fast_v1";
CandidateConfig load_candidate_config_from_env()
{
    CandidateConfig config;
    const char* raw_candidate_env = std::getenv("LORR_CANDIDATE");
    config.raw_candidate = lower_copy(raw_candidate_env ? std::string(raw_candidate_env) : std::string(kBranchDefaultCandidate));
    return config;
}
"""


class PreSubmitRiskCheckTest(unittest.TestCase):
    def write_root(self, candidate_config_cpp: str) -> Path:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        (root / "src").mkdir()
        (root / "src" / "CandidateConfig.cpp").write_text(candidate_config_cpp, encoding="utf-8")
        return root

    def test_baseline_runtime_default_passes(self):
        root = self.write_root(BASELINE_CONFIG)
        self.assertEqual(collect_risks(root, []), [])

    def test_time_budget_5ms_runtime_default_is_blocked(self):
        root = self.write_root(TIME_BUDGET_5MS_DEFAULT)
        risks = collect_risks(root, [])
        self.assertEqual(len(risks), 1)
        self.assertIn("time_budget_v1", risks[0])
        self.assertIn("5 ms", risks[0])

    def test_cli_root_uses_explicit_root(self):
        root = self.write_root(BASELINE_CONFIG)
        self.assertEqual(main(["--root", str(root)]), 0)

    def test_scheduler_fast_runtime_default_is_blocked(self):
        root = self.write_root(SCHEDULER_FAST_DEFAULT)
        risks = collect_risks(root, [])
        self.assertEqual(len(risks), 1)
        self.assertIn("scheduler_fast_v1", risks[0])

    def test_candidate_config_time_budget_10ms_is_blocked(self):
        root = self.write_root(BASELINE_CONFIG)
        config = root / "candidate.yaml"
        config.write_text(
            """
{
  "candidate": "submit_v5_time_budget_10ms",
  "variants": {
    "candidate": {
      "env": {
        "LORR_CANDIDATE": "time_budget_v1",
        "LORR_TIME_BUDGET_MS": "10"
      }
    }
  }
}
""",
            encoding="utf-8",
        )
        risks = collect_risks(root, [config])
        self.assertEqual(len(risks), 1)
        self.assertIn("10 ms", risks[0])

    def test_candidate_config_high_time_budget_cap_passes(self):
        root = self.write_root(BASELINE_CONFIG)
        config = root / "candidate.yaml"
        config.write_text(
            """
{
  "candidate": "time_budget_high_cap",
  "variants": {
    "candidate": {
      "env": {
        "LORR_CANDIDATE": "time_budget_v1",
        "LORR_TIME_BUDGET_MS": "100"
      }
    }
  }
}
""",
            encoding="utf-8",
        )
        self.assertEqual(collect_risks(root, [config]), [])


if __name__ == "__main__":
    unittest.main()
