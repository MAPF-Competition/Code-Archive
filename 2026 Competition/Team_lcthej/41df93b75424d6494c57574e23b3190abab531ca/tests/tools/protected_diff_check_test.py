import tempfile
import unittest
from pathlib import Path

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))

import protected_diff_check


EVAL_TEXT = """# Evaluation Process

## Unmodified Files

In **any track** of the competition, don't modify or interfere with any start kit functionalities, including those in the following files:
```
src/ActionModel.cpp, inc/SharedEnv.h,
default_planner/planner.cpp
```

In the **executor track**, don't modify or interfere with any start kit functionalities, including those in the following files:
```
inc/MAPFPlanner.h, src/MAPFPlanner.cpp, inc/TaskScheduler.h, src/TaskScheduler.cpp, inc/Entry.h, src/Entry.cpp, inc/Plan.h
```

In the **scheduler track**, don't modify or interfere with any start kit functionalities, including those in the following files:
```
inc/MAPFPlanner.h, src/MAPFPlanner.cpp, inc/Entry.h, src/Entry.cpp, inc/Executor.h, src/Executor.cpp, inc/Plan.h
```

This restriction is broader than file edits.
"""


class ProtectedDiffCheckTest(unittest.TestCase):
    def test_track_specific_protected_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            eval_path = Path(tmp) / "Evaluation_Environment.md"
            eval_path.write_text(EVAL_TEXT, encoding="utf-8")

            combined, warnings = protected_diff_check.parse_protected_paths(eval_path, "combined")
            self.assertFalse(warnings)
            self.assertIn("src/ActionModel.cpp", combined)
            self.assertNotIn("src/TaskScheduler.cpp", combined)
            self.assertNotIn("src/Executor.cpp", combined)

            strict, warnings = protected_diff_check.parse_protected_paths(eval_path, "strict")
            self.assertFalse(warnings)
            self.assertIn("src/TaskScheduler.cpp", strict)
            self.assertIn("src/Executor.cpp", strict)

            all_paths, warnings = protected_diff_check.parse_protected_paths(eval_path, "all")
            self.assertFalse(warnings)
            self.assertEqual(strict, all_paths)

            scheduler, _ = protected_diff_check.parse_protected_paths(eval_path, "scheduler")
            self.assertIn("src/Executor.cpp", scheduler)
            self.assertNotIn("src/TaskScheduler.cpp", scheduler)

            executor, _ = protected_diff_check.parse_protected_paths(eval_path, "executor")
            self.assertIn("src/TaskScheduler.cpp", executor)
            self.assertNotIn("src/Executor.cpp", executor)


if __name__ == "__main__":
    unittest.main()
