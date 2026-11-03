# Unit tests for tools/planviz_event_diag.py (plan node M0, PLANVIZ_REVIEW_CORRECTION_PLAN §4 M0 / §3.4).
#
# TDD contract (RED before GREEN): this file is written before the tool exists.
# It encodes the three correctness anchors from the plan against a SYNTHESIZED
# fixture with the same structural shape as the 2026 LoRR result JSON:
#   1. a waypoint 0 -> 1 switch is marked at the exact reach tick;
#   2. the pre-switch traversed path (REACH, dist 0 to old waypoint) is
#      distinguishable from the new-goal straight-line overlay (GOAL_CHANGE,
#      full exact distance to the new waypoint) at the same tick;
#   3. a distance rise-then-fall sequence is reported (goal-change dist,
#      TREND_PEAK extremum, terminal dist).
# It also pins the known garbage-first-timestamp defect handling (plan §3.1):
# a first actual-schedule timestamp greater than makespan is treated as tick 0
# WITH a warning.
#
# Replay semantics are the canonical ones documented in
# atlas/tools/path_accounting.py (taken from the writer, src/Simulator.cpp):
# run-length ticks merge across chunks, the action counter is the agent's and
# carries across runs and waits, delayIntervals are half-open and stall
# progress, chunk headers repeat the START state.

import io
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stdout

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(_REPO_ROOT, "tools"))

import planviz_event_diag as ped  # noqa: E402


MAP_TEXT = """type octile
height 8
width 8
map
@@@@@@@@
@......@
@......@
@.@@@@.@
@......@
@......@
@......@
@@@@@@@@
"""

# Agent 0 (counter_max=1 so one primitive per tick, for hand-checkable ticks):
#   start (1,1) facing E; task 7 waypoints wp0=(1,4), wp1=(4,1).
#   F5: reaches wp0=(1,4) at tick 3 mid-run, overshoots east to (1,6) by t5.
#   R2: turn E->S->W. F5: back west to (1,1) by t12. C1: W->S. F3: down to
#   wp1=(4,1) at tick 16. W4 pads to makespan 20.
# Exact BFS to wp1 from the walk: 6 (t3) -> 7 -> 8 (attained t5) -> ... -> 0,
# i.e. an authored rise-then-fall with peak 8 attained at tick 5.
# The F run is split across two chunks (F 3 | F 2) to pin cross-chunk merging.
# actualSchedule[0] starts with a garbage first timestamp (999999 > makespan).
FIXTURE = {
    "actionModel": "MAPF_T",
    "version": "2026 LoRR",
    "teamSize": 2,
    "makespan": 20,
    "agentMaxCounter": 1,
    "outputSegmentSize": 10,
    "start": [[1, 1, "E"], [5, 5, "N"]],
    "delayIntervals": [[], []],
    "actualPaths": [
        "[(0,1,1,0,0):(F 5,R 2,F 3)][(10,1,1,0,0):(F 2,C 1,F 3,W 4)]",
        "[(0,5,5,3,0):(W 10)][(10,5,5,3,0):(W 10)]",
    ],
    "events": [[3, 0, 7, 1], [16, 0, 7, 2]],
    "tasks": [[7, 0, [1, 4, 4, 1]]],
    "actualSchedule": ["999999:7,17:-1", "0:-1"],
}


def _load_fixture_grid():
    lines = MAP_TEXT.splitlines()
    idx = lines.index("map") + 1
    grid = [row.ljust(8) for row in lines[idx:idx + 8]]
    return grid, 8, 8


def _rows_of_kind(rows, kind):
    return [r for r in rows if r["kind"] == kind]


class MapAndBfsTest(unittest.TestCase):

    def test_load_map_parses_lorr_map_format(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "mini.map")
            with open(path, "w") as f:
                f.write(MAP_TEXT)
            grid, h, w = ped.load_map(path)
        self.assertEqual((h, w), (8, 8))
        self.assertEqual(grid[0], "@@@@@@@@")
        self.assertEqual(grid[3][2], "@")
        self.assertEqual(grid[3][1], ".")

    def test_bfs_exact_distance_exceeds_manhattan_around_wall(self):
        grid, h, w = _load_fixture_grid()
        dist = ped.bfs_dist(grid, h, w, (4, 2))
        # (2,2) -> (4,2): Manhattan 2, but the row-3 wall forces a detour of 4.
        self.assertEqual(dist[(2, 2)], 4)
        self.assertEqual(ped.manhattan((2, 2), (4, 2)), 2)


class ReplayTest(unittest.TestCase):

    def test_runs_merge_across_chunk_boundaries(self):
        runs = ped.parse_runs(FIXTURE["actualPaths"][0])
        # F 3 at the end of chunk 0 merges with F 2 at the start of chunk 1.
        self.assertIn(["F", 5], [list(r) for r in runs])
        self.assertEqual(sum(n for _, n in runs), 20)

    def test_replay_positions_counter_one(self):
        grid, h, w = _load_fixture_grid()
        pos = ped.replay_positions(
            FIXTURE["actualPaths"][0], (1, 1, ped.ORI["E"]), 1, grid, h, w, [])
        self.assertEqual(pos[0], (1, 1))
        self.assertEqual(pos[3], (1, 4))   # reach tick for waypoint 0
        self.assertEqual(pos[5], (1, 6))   # overshoot east
        self.assertEqual(pos[12], (1, 1))  # back west
        self.assertEqual(pos[16], (4, 1))  # reach tick for waypoint 1
        self.assertEqual(pos[20], (4, 1))  # final state after W padding

    def test_replay_counter_carries_across_waits(self):
        # agentMaxCounter=3: F 7 = two completed moves plus one carried tick;
        # W 2 must not reset the counter; F 2 completes the third move.
        grid, h, w = _load_fixture_grid()
        pos = ped.replay_positions(
            "[(0,1,1,0,0):(F 7,W 2,F 2)]", (1, 1, ped.ORI["E"]), 3,
            grid, h, w, [])
        self.assertEqual(pos[3], (1, 2))
        self.assertEqual(pos[6], (1, 3))
        self.assertEqual(pos[10], (1, 3))
        self.assertEqual(pos[11], (1, 4))

    def test_replay_delay_intervals_stall_progress(self):
        # delayIntervals are half-open [lo, hi): ticks 0 and 1 stall.
        grid, h, w = _load_fixture_grid()
        pos = ped.replay_positions(
            "[(0,1,1,0,0):(F 3)]", (1, 1, ped.ORI["E"]), 1,
            grid, h, w, [[0, 2]])
        self.assertEqual(pos[2], (1, 1))
        self.assertEqual(pos[3], (1, 2))


class ScheduleParseTest(unittest.TestCase):

    def test_garbage_first_timestamp_repaired_to_zero_with_warning(self):
        # Plan §3.1: TaskManager records the first assignment with an
        # uninitialized member; a first timestamp > makespan is treated as
        # tick 0 WITH a warning.
        entries, warnings = ped.parse_schedule("999999:7,17:-1", 20)
        self.assertEqual(entries, [(0, 7), (17, -1)])
        self.assertTrue(any("first schedule timestamp" in w for w in warnings))

    def test_valid_schedule_has_no_warning(self):
        entries, warnings = ped.parse_schedule("0:50,190:-1,200:32", 3000)
        self.assertEqual(entries, [(0, 50), (190, -1), (200, 32)])
        self.assertEqual(warnings, [])


class DiagnoseTest(unittest.TestCase):

    def setUp(self):
        grid, h, w = _load_fixture_grid()
        self.report = ped.diagnose(FIXTURE, grid, h, w, agent=0, t0=0, t1=20)
        self.rows = self.report["rows"]

    def test_goal_change_marked_at_exact_reach_tick(self):
        # Anchor 1: waypoint 0 -> 1 switch marked at the exact reach tick (3).
        changes = _rows_of_kind(self.rows, "GOAL_CHANGE")
        self.assertEqual(len(changes), 1)
        gc = changes[0]
        self.assertEqual(gc["tick"], 3)
        self.assertEqual(gc["task"], 7)
        self.assertEqual(gc["note"], "waypoint 0 -> 1")
        self.assertEqual(gc["cursor"], 1)

    def test_pre_switch_path_distinct_from_new_goal_overlay(self):
        # Anchor 2: at the switch tick the tool emits BOTH a REACH row for the
        # old waypoint (distance 0, the traversed path's end) and a
        # GOAL_CHANGE row for the new waypoint (full exact distance, the
        # straight-line overlay PlanViz draws). Same tick, different targets.
        reach = [r for r in _rows_of_kind(self.rows, "REACH") if r["tick"] == 3]
        change = [r for r in _rows_of_kind(self.rows, "GOAL_CHANGE")
                  if r["tick"] == 3]
        self.assertEqual(len(reach), 1)
        self.assertEqual(len(change), 1)
        self.assertEqual(reach[0]["target"], (1, 4))
        self.assertEqual(reach[0]["bfs"], 0)
        self.assertEqual(change[0]["target"], (4, 1))
        self.assertEqual(change[0]["bfs"], 6)
        self.assertNotEqual(reach[0]["target"], change[0]["target"])

    def test_distance_rise_then_fall_reported(self):
        # Anchor 3: dist to the new goal is 6 at the switch, rises to 8
        # (attained at tick 5), then falls to 0 at tick 16 — the tool must
        # report the full rise-then-fall (real-file shape: 33 -> 38 -> 18).
        gc = _rows_of_kind(self.rows, "GOAL_CHANGE")[0]
        peaks = _rows_of_kind(self.rows, "TREND_PEAK")
        self.assertEqual(len(peaks), 1)
        self.assertEqual(peaks[0]["tick"], 5)
        self.assertEqual(peaks[0]["bfs"], 8)
        final_reach = [r for r in _rows_of_kind(self.rows, "REACH")
                       if r["tick"] == 16]
        self.assertEqual(final_reach[0]["bfs"], 0)
        self.assertEqual([gc["bfs"], peaks[0]["bfs"], final_reach[0]["bfs"]],
                         [6, 8, 0])

    def test_window_rows_carry_task_and_cursor(self):
        start = _rows_of_kind(self.rows, "WINDOW_START")[0]
        self.assertEqual(start["tick"], 0)
        self.assertEqual(start["task"], 7)
        self.assertEqual(start["cursor"], 0)
        self.assertEqual(start["target"], (1, 4))
        self.assertEqual(start["bfs"], 3)
        end = _rows_of_kind(self.rows, "WINDOW_END")[0]
        self.assertEqual(end["tick"], 20)
        self.assertIsNone(end["task"])

    def test_finish_and_unassign_hole_visible(self):
        # Task completes at tick 16; the -1 repair lands at tick 17 — the
        # schedule hole (plan §3.5 shape) must be visible as separate rows.
        finish = _rows_of_kind(self.rows, "FINISH")
        self.assertEqual(len(finish), 1)
        self.assertEqual(finish[0]["tick"], 16)
        unassign = _rows_of_kind(self.rows, "UNASSIGN")
        self.assertEqual(len(unassign), 1)
        self.assertEqual(unassign[0]["tick"], 17)

    def test_executed_action_totals_over_window(self):
        self.assertEqual(self.report["totals"],
                         {"F": 13, "R": 2, "C": 1, "W": 4})

    def test_row_action_suffix_since_previous_row(self):
        end = _rows_of_kind(self.rows, "WINDOW_END")[0]
        # Previous row is UNASSIGN at tick 17; ticks [17, 20) are all waits.
        self.assertEqual(end["actions"], {"F": 0, "R": 0, "C": 0, "W": 3})

    def test_garbage_first_timestamp_warning_propagates(self):
        self.assertTrue(any("first schedule timestamp" in w
                            for w in self.report["warnings"]))

    def test_event_position_alignment_is_verified(self):
        # The tool self-checks that the replayed position at every event tick
        # equals the reached waypoint; the clean fixture must not warn.
        self.assertFalse(any("event/position mismatch" in w
                             for w in self.report["warnings"]))


class CliTest(unittest.TestCase):

    def test_main_end_to_end_prints_table_and_warning(self):
        with tempfile.TemporaryDirectory() as tmp:
            json_path = os.path.join(tmp, "result.json")
            map_path = os.path.join(tmp, "mini.map")
            with open(json_path, "w") as f:
                json.dump(FIXTURE, f)
            with open(map_path, "w") as f:
                f.write(MAP_TEXT)
            out = io.StringIO()
            with redirect_stdout(out):
                rc = ped.main(["--json", json_path, "--map", map_path,
                               "--agent", "0", "--from-tick", "0",
                               "--to-tick", "20"])
        text = out.getvalue()
        self.assertEqual(rc, 0)
        self.assertIn("waypoint 0 -> 1", text)
        self.assertIn("TREND_PEAK", text)
        self.assertIn("GOAL_CHANGE", text)
        self.assertIn("first schedule timestamp", text)
        self.assertIn("F=13", text)

    def test_main_rejects_unknown_agent(self):
        with tempfile.TemporaryDirectory() as tmp:
            json_path = os.path.join(tmp, "result.json")
            map_path = os.path.join(tmp, "mini.map")
            with open(json_path, "w") as f:
                json.dump(FIXTURE, f)
            with open(map_path, "w") as f:
                f.write(MAP_TEXT)
            out = io.StringIO()
            with redirect_stdout(out):
                rc = ped.main(["--json", json_path, "--map", map_path,
                               "--agent", "99"])
        self.assertNotEqual(rc, 0)


if __name__ == "__main__":
    unittest.main()
