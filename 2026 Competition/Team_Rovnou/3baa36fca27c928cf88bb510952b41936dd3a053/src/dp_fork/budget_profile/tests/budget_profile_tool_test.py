#!/usr/bin/env python3
"""Contract tests for the dp_fork per-map budget profile generator."""

from __future__ import annotations

import importlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


MODULE_ROOT = Path(__file__).resolve().parents[1]
FIXTURE_ROOT = Path(__file__).resolve().parent / "fixtures"
sys.path = [str(MODULE_ROOT), *sys.path]


class BudgetProfileToolTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.module = importlib.import_module("budget_profile")
        manifest = cls.module.load_manifest(FIXTURE_ROOT / "manifest.json")
        cls.report = cls.module.build_report(manifest)
        cls.serialized = cls.module.report_to_dict(cls.report)

    def test_extracts_timing_distribution_and_result_receipts(self) -> None:
        maze = self.serialized["instances"][0]

        self.assertEqual(maze["name"], "maze_fixture")
        self.assertEqual(maze["phases"]["scheduler"]["avg_ms"], 2.0)
        self.assertEqual(maze["phases"]["planner"]["p95_ms"], 12.0)
        self.assertEqual(maze["phases"]["executor"]["max_ms"], 0.3)
        self.assertEqual(maze["tasks_finished"], 341)
        self.assertEqual(maze["schedule_errors"], 3)
        self.assertEqual(maze["max_rss_kb"], 48000)
        self.assertEqual(maze["knobs"]["sa"], "auto")
        self.assertEqual(maze["local"]["agents"], 40)
        self.assertEqual(maze["local"]["horizon"], 3000)

    def test_classifies_budget_regimes_without_linear_runtime_claims(self) -> None:
        instances = {
            instance["name"]: instance
            for instance in self.serialized["instances"]
        }

        self.assertEqual(instances["maze_fixture"]["regime"], "headroom")
        self.assertEqual(instances["bos_fixture"]["regime"], "frank-wolfe-bound")
        self.assertEqual(instances["iron_fixture"]["regime"], "guide-astar-bound")
        self.assertEqual(
            instances["room_sa_fixture"]["regime"], "portfolio-search-bound"
        )
        self.assertEqual(instances["iron_fixture"]["deadline"]["timeouts"], 1)
        self.assertEqual(instances["iron_fixture"]["deadline"]["status"], "exceeded")
        self.assertEqual(instances["iron_fixture"]["guide_supply_pct"], 0.56)
        self.assertNotIn("predicted_runtime_ms", instances["iron_fixture"]["scaling"])
        self.assertEqual(instances["iron_fixture"]["scaling"]["agent_ratio"], 5.0)

    def test_recommends_search_only_where_the_measured_bottleneck_allows_it(self) -> None:
        recommendations = {
            instance["name"]: instance["search_policy"]
            for instance in self.serialized["instances"]
        }

        self.assertEqual(recommendations["maze_fixture"]["astar"], "expand")
        self.assertEqual(recommendations["maze_fixture"]["sa"], "expand")
        self.assertEqual(recommendations["bos_fixture"]["flow"], "optimize-first")
        self.assertEqual(recommendations["bos_fixture"]["sa"], "hold")
        self.assertEqual(recommendations["iron_fixture"]["astar"], "bounded-only")
        self.assertEqual(recommendations["iron_fixture"]["sa"], "hold")
        self.assertEqual(
            recommendations["room_sa_fixture"]["sa"], "realization-first"
        )

    def test_renders_machine_readable_json_and_theme_driven_html(self) -> None:
        html = self.module.render_html(self.report)

        self.assertIn("Budget profile fixture", html)
        self.assertIn("guide-astar-bound", html)
        self.assertIn("--budget-used:", html)
        self.assertIn('data-chart="window-breakdown"', html)
        self.assertIn('data-segment="scheduler"', html)
        self.assertIn('data-segment="guide-astar"', html)
        self.assertIn('data-segment="frank-wolfe"', html)
        self.assertIn('data-segment="search-rollout"', html)
        self.assertIn('data-segment="planner-other"', html)
        self.assertIn('data-segment="idle"', html)
        self.assertIn("agents", html)
        self.assertIn("map", html)
        self.assertIn("blocked", html)
        self.assertIn("sched avg/p95 (max)", html)
        self.assertIn("planner avg/p95 (max)", html)
        self.assertIn("exec/tick avg/p95 (max)", html)
        self.assertNotIn('style="background:', html)
        self.assertNotIn('style="color:', html)
        self.assertNotIn('style="font-family:', html)
        self.assertNotIn("<script", html)

        with tempfile.TemporaryDirectory() as temporary_directory:
            output_root = Path(temporary_directory)
            json_path = output_root / "profile.json"
            html_path = output_root / "profile.html"
            self.module.write_report(self.report, json_path, html_path)
            reloaded = json.loads(json_path.read_text(encoding="utf-8"))

            self.assertEqual(reloaded, self.serialized)
            self.assertEqual(html_path.read_text(encoding="utf-8"), html)

    def test_rejects_duplicate_instance_names(self) -> None:
        manifest_data = json.loads(
            (FIXTURE_ROOT / "manifest.json").read_text(encoding="utf-8")
        )
        absolute_instances = [
            {
                **instance,
                **{
                    key: str(FIXTURE_ROOT / instance[key])
                    for key in ("log", "result", "time")
                    if key in instance
                },
            }
            for instance in manifest_data["instances"]
        ]
        manifest_data = {**manifest_data, "instances": absolute_instances}
        duplicate_instance = {**manifest_data["instances"][0]}
        invalid_manifest = {
            **manifest_data,
            "instances": [*manifest_data["instances"], duplicate_instance],
        }

        with tempfile.TemporaryDirectory() as temporary_directory:
            manifest_path = Path(temporary_directory) / "manifest.json"
            manifest_path.write_text(json.dumps(invalid_manifest), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "duplicate instance name"):
                self.module.load_manifest(manifest_path)

    def test_comparison_contract_requires_one_horizon_and_exact_map_set(self) -> None:
        manifest_data = json.loads(
            (FIXTURE_ROOT / "manifest.json").read_text(encoding="utf-8")
        )
        manifest_data = {
            **manifest_data,
            "instances": [
                {
                    **instance,
                    **{
                        key: str(FIXTURE_ROOT / instance[key])
                        for key in ("log", "result", "time")
                        if key in instance
                    },
                }
                for instance in manifest_data["instances"]
            ],
        }
        names = [instance["name"] for instance in manifest_data["instances"]]
        comparison = {"horizon": 3000, "required_instances": names}
        inconsistent_instance = {
            **manifest_data["instances"][0],
            "local": {**manifest_data["instances"][0]["local"], "horizon": 2999},
        }
        inconsistent_manifest = {
            **manifest_data,
            "comparison": comparison,
            "instances": [inconsistent_instance, *manifest_data["instances"][1:]],
        }
        missing_map_manifest = {
            **manifest_data,
            "comparison": comparison,
            "instances": manifest_data["instances"][:-1],
        }

        for invalid_manifest, message in (
            (inconsistent_manifest, "comparison horizon"),
            (missing_map_manifest, "required_instances"),
        ):
            with self.subTest(message=message), tempfile.TemporaryDirectory() as temp:
                manifest_path = Path(temp) / "manifest.json"
                manifest_path.write_text(
                    json.dumps(invalid_manifest), encoding="utf-8"
                )
                with self.assertRaisesRegex(ValueError, message):
                    self.module.load_manifest(manifest_path)

    def test_box_runner_plan_is_frozen_to_all_eight_maps_at_3000_ticks(self) -> None:
        runner = MODULE_ROOT / "run_box_profile.sh"
        completed = subprocess.run(
            ["bash", str(runner), "--print-plan"],
            check=True,
            capture_output=True,
            text=True,
        )
        plan_lines = completed.stdout.strip().splitlines()

        self.assertEqual(len(plan_lines), 8)
        self.assertTrue(all("ticks=3000" in line for line in plan_lines))
        self.assertEqual(
            [line.split()[0] for line in plan_lines],
            [
                "maze_40",
                "random_400",
                "room_150",
                "room_syn",
                "fulfill_2500",
                "bos_600",
                "orz_1800",
                "ironmini_2000",
            ],
        )


if __name__ == "__main__":
    unittest.main()
