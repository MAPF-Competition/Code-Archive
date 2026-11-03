import contextlib
import csv
import io
import tempfile
import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

import update_online_log  # noqa: E402


class OnlineLogTest(unittest.TestCase):
    def test_add_validate_and_list_online_row(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "online_results.csv"
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                rc = update_online_log.main([
                    "--log", str(log),
                    "add",
                    "--date-utc", "2026-06-23T00:00:00Z",
                    "--submission-id", "sub-1",
                    "--branch", "candidate/scheduler-fast-v1",
                    "--git-sha", "abcdef123456",
                    "--candidate", "scheduler_fast_v1",
                    "--enabled-modules", "scheduler_fast_v1,metrics_off",
                    "--local-gate", "PASS_SUBMIT_CANDIDATE",
                    "--online-score", "1.23",
                    "--instance-id", "maze-hidden",
                    "--online-tasks", "105",
                    "--baseline-or-prev-tasks", "100",
                    "--notes", "one hypothesis",
                ])
            self.assertEqual(rc, 0)
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(update_online_log.main(["--log", str(log), "validate"]), 0)
            with log.open(encoding="utf-8", newline="") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["ratio"], "1.050000")

    def test_validate_rejects_bad_ratio(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "online_results.csv"
            log.write_text(
                ",".join(update_online_log.FIELDS) + "\n" +
                "2026-06-23T00:00:00Z,sub-1,main,abc,cand,mod,PASS_SUBMIT_CANDIDATE,1.0,i1,10,5,1.000000,bad\n",
                encoding="utf-8",
            )
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(update_online_log.main(["--log", str(log), "validate"]), 1)


if __name__ == "__main__":
    unittest.main()
