#!/usr/bin/env python3
"""M1 legal same-cohort accounting contract.

The production reader must prove instance identity and replay legality before it
compares aggregate path work on the intersection of completed task ids.  These
fixtures deliberately make per-arm completion sets differ, because comparing
each arm's own cohort is the exact selection bias M1 exists to prevent.
"""
import hashlib
import importlib.util
import json
import os
import sys
import tempfile
import unittest


TOOLS = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "..", "tools"))
ATLAS = os.path.dirname(TOOLS)


def load_module(name):
    saved = sys.argv
    sys.argv = [saved[0]]
    try:
        spec = importlib.util.spec_from_file_location(name, os.path.join(TOOLS, name + ".py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        sys.argv = saved


M1 = load_module("m1_accounting")


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        digest.update(stream.read())
    return digest.hexdigest()


def read_text(path):
    with open(path, encoding="utf-8") as stream:
        return stream.read()


def read_json(path):
    with open(path, encoding="utf-8") as stream:
        return json.load(stream)


def rle(actions):
    runs = []
    for action in actions:
        if runs and runs[-1][0] == action:
            runs[-1][1] += 1
        else:
            runs.append([action, 1])
    body = ",".join(f"{action} {count}" for action, count in runs)
    return f"[(0,0,0,0,0):({body})]"


class M1AccountingContract(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = self.temp.name
        os.makedirs(os.path.join(self.root, "instances"))
        self.map_path = self.write(
            "instances/map.map",
            "type octile\nheight 3\nwidth 4\nmap\n....\n....\n....\n",
        )
        self.agent_path = self.write("instances/agents.agents", "2\n0,0,E\n2,0,E\n")
        self.task_path = self.write("instances/tasks.tasks", "2\n0,2,2,2\n2,2\n")
        self.instance_path = self.write_json(
            "instances/demo.json",
            {
                "mapFile": "map.map",
                "agentFile": "agents.agents",
                "taskFile": "tasks.tasks",
                "teamSize": 2,
                "delayConfig": {"seed": 0},
            },
        )
        self.registry = self.write("instances.tsv", "demo instances/demo.json\n")

        # Arm A finishes tasks 10 and 20. Task 10 takes its exact four-move
        # route and has one resolver-demoted tick (planner F, actual W).
        a0 = list("FFRWFF") + ["W"] * 6
        a1 = list("FFF") + ["W"] * 9
        p0 = list("FFRFFF") + ["W"] * 6
        self.a_json = self.write_run(
            "a.json",
            [a0, a1],
            [p0, a1],
            ["999999:10,6:-1", "999999:20,3:-1"],
            [[2, 0, 10, 1], [6, 0, 10, 2], [3, 1, 20, 1]],
            tasks_finished=2,
        )
        self.a_log = self.write_log("a.log", self.a_json, "controller=atlas")

        # Arm B finishes only task 10 and takes a legal six-forward detour.
        b0 = list("RF CFFCF R RFF".replace(" ", "")) + ["W"]
        self.assertEqual(len(b0), 12)
        b1 = ["W"] * 12
        self.b_json = self.write_run(
            "b.json",
            [b0, b1],
            [b0, b1],
            ["999999:10,11:-1", "999999:-1"],
            [[7, 0, 10, 1], [11, 0, 10, 2]],
            tasks_finished=1,
        )
        self.b_log = self.write_log("b.log", self.b_json, "controller=incumbent")

    def write(self, relative, value):
        path = os.path.join(self.root, relative)
        with open(path, "w", encoding="utf-8") as stream:
            stream.write(value)
        return path

    def write_json(self, relative, value):
        return self.write(relative, json.dumps(value, separators=(",", ":")))

    def write_run(self, relative, actual, planned, schedules, events, tasks_finished):
        return self.write_json(
            relative,
            {
                "teamSize": 2,
                "makespan": 12,
                "agentMaxCounter": 1,
                "start": [[0, 0, "E"], [2, 0, "E"]],
                "actualPaths": [rle(row) for row in actual],
                "plannerPaths": [rle(row) for row in planned],
                "actualSchedule": schedules,
                "delayIntervals": [[], []],
                "tasks": [[10, 0, [0, 2, 2, 2]], [20, 0, [2, 3]]],
                "events": events,
                "numTaskFinished": tasks_finished,
                "numPlannerErrors": 0,
                "numScheduleErrors": 0,
                "numEntryTimeouts": 0,
            },
        )

    def write_log(self, relative, run_json, arm):
        fields = {
            "key": "demo",
            "path": "instances/demo.json",
            "inst_sha": sha256(self.instance_path)[:12],
            "variant": "demo.json",
            "variant_sha": sha256(self.instance_path)[:12],
            "map_sha": sha256(self.map_path)[:12],
            "task_sha": sha256(self.task_path)[:12],
            "agent_sha": sha256(self.agent_path)[:12],
            "dims": "3x4",
            "agents": "2",
            "seed": "0",
            "horizon": "12",
            "build": "deadbee-20260720T000000Z",
            "json_sha": sha256(run_json),
            "bin_sha": "f00baa",
            "bin_sha_after": "f00baa",
            "src_commit": "deadbee",
            "src_dirty": "0",
            "src_tree": "clean",
            "tasks": str(read_json(run_json)["numTaskFinished"]),
            "timeouts": "0",
            "arm": arm,
        }
        line = "[PROV] " + " ".join(f"{key}={value}" for key, value in fields.items())
        return self.write(relative, line + "\n")

    def analyse(self):
        return M1.analyse_pair(
            registry_path=self.registry,
            root=self.root,
            key="demo",
            arm_a=(self.a_log, self.a_json),
            arm_b=(self.b_log, self.b_json),
        )

    def test_pair_uses_the_intersection_of_completed_task_ids(self):
        report = self.analyse()
        self.assertEqual(report["cohort"]["task_ids"], [10])
        self.assertEqual(report["cohort"]["tasks"], 1)
        self.assertEqual(report["a"]["completed_tasks"], 2)
        self.assertEqual(report["b"]["completed_tasks"], 1)
        self.assertEqual(report["a"]["cohort_coverage"], 0.5)
        self.assertEqual(report["b"]["cohort_coverage"], 1.0)

    def test_wasted_distance_uses_aggregate_numerators(self):
        report = self.analyse()
        self.assertEqual(report["a"]["cohort_forward_moves"], 4)
        self.assertEqual(report["b"]["cohort_forward_moves"], 6)
        self.assertEqual(report["a"]["cohort_service_lower_bound"], 4)
        self.assertEqual(report["b"]["cohort_service_lower_bound"], 4)
        self.assertEqual(report["a"]["cohort_wasted_moves"], 0)
        self.assertEqual(report["b"]["cohort_wasted_moves"], 2)

    def test_forward_and_tick_conservation_close(self):
        report = self.analyse()
        for arm in (report["a"], report["b"]):
            self.assertTrue(arm["forward_conservation"]["closes"])
            self.assertTrue(arm["tick_conservation"]["closes"])
        self.assertEqual(report["a"]["loss_ticks"]["contended"], 1)
        self.assertEqual(report["a"]["loss_ticks"]["no_progress"], 2)

    def test_provenance_hash_tamper_is_refused(self):
        with open(self.a_json, "a", encoding="utf-8") as stream:
            stream.write(" ")
        with self.assertRaises(M1.Refuse):
            self.analyse()

    def test_variant_hash_is_required(self):
        text = read_text(self.a_log)
        self.write("a.log", text.replace(" variant_sha=" + sha256(self.instance_path)[:12], ""))
        with self.assertRaises(M1.Refuse):
            self.analyse()

    def test_runner_and_comparator_carry_variant_hash(self):
        runner = read_text(os.path.join(TOOLS, "run_instance.sh"))
        comparator = read_text(os.path.join(TOOLS, "compare.sh"))
        self.assertIn("variant_sha=", runner)
        self.assertIn("'variant_sha'", comparator)

    def test_registry_identity_mismatch_is_refused(self):
        self.write("instances.tsv", "demo instances/other.json\n")
        with self.assertRaises(M1.Refuse):
            self.analyse()

    def test_illegal_forward_replay_is_refused_even_with_matching_hash(self):
        value = read_json(self.a_json)
        value["actualPaths"][0] = rle(list("FFFF") + ["W"] * 8)
        self.write_json("a.json", value)
        self.a_log = self.write_log("a.log", self.a_json, "controller=atlas")
        with self.assertRaises(M1.Refuse):
            self.analyse()

    def test_exact_distance_cache_has_a_fixed_memory_bound(self):
        cache = M1.DistanceCache(["...", "..."])
        for goal in ((0, 0), (0, 1), (0, 2), (1, 0), (1, 1)):
            self.assertEqual(cache.distance(goal, goal), 0)
        self.assertLessEqual(len(cache.tables), M1.MAX_DISTANCE_TABLES)


if __name__ == "__main__":
    unittest.main(verbosity=2)
