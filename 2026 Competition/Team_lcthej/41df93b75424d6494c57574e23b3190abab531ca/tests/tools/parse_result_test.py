import json
import tempfile
import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))

from parse_result import parse_result_file  # noqa: E402


class ParseResultTest(unittest.TestCase):
    def write_json(self, data):
        tmp = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        with tmp:
            json.dump(data, tmp)
        return Path(tmp.name)

    def test_root_num_task_finished(self):
        path = self.write_json({"numTaskFinished": 7, "teamSize": 2})
        result = parse_result_file(path)
        self.assertTrue(result["parse_success"])
        self.assertEqual(result["completed_tasks"], 7)

    def test_nested_tasks_completed(self):
        path = self.write_json({"summary": {"tasks_completed": "3"}})
        result = parse_result_file(path)
        self.assertTrue(result["parse_success"])
        self.assertEqual(result["completed_tasks"], 3)

    def test_invalid_when_count_missing(self):
        path = self.write_json({"teamSize": 2, "events": []})
        result = parse_result_file(path)
        self.assertFalse(result["parse_success"])
        self.assertIsNone(result["completed_tasks"])

    def test_invalid_json(self):
        tmp = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        with tmp:
            tmp.write("{")
        result = parse_result_file(Path(tmp.name))
        self.assertFalse(result["parse_success"])
        self.assertIn("invalid JSON", result["error"])


if __name__ == "__main__":
    unittest.main()
