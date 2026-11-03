import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from experiment_common import load_json_yaml  # noqa: E402


class CandidateConfigFilesTest(unittest.TestCase):
    def test_submit_v1_config_is_json_compatible_and_guarded(self):
        config = load_json_yaml(ROOT / "configs" / "candidates" / "submit_v1_scheduler_guarded.yaml")
        self.assertEqual(config["candidate"], "submit_v1_scheduler_guarded")
        env = config["variants"]["candidate"]["env"]
        self.assertEqual(env["LORR_CANDIDATE"], "scheduler_fast_v1")
        self.assertEqual(env["LORR_DOMAIN_GUARD_ENABLE"], "1")
        self.assertEqual(env["LORR_DOMAIN_GUARD_ALLOW_DOMAINS"], "maze,room,random,city")
        self.assertEqual(env["LORR_DOMAIN_GUARD_MAX_AGENTS"], "800")
        self.assertEqual(env["LORR_SILLM_DISABLE"], "1")
        self.assertEqual(env["LORR_SOTA_DISABLE"], "1")


if __name__ == "__main__":
    unittest.main()

