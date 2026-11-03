#!/usr/bin/env python3
"""M1: provenance-closed, legal, same-cohort path and tick accounting.

This is an offline reader.  It never starts a benchmark and never changes a
planner decision.  A comparison is emitted only after both run artifacts name
the registered instance, share one binary/source/input, replay legally, and
close their forward and robot-tick conservation equations.
"""
import argparse
from collections import OrderedDict, defaultdict, deque
import hashlib
import importlib.util
import json
import os
import sys


HERE = os.path.dirname(os.path.abspath(__file__))
MAX_DISTANCE_TABLES = 4


def load_tool(name):
    saved = sys.argv
    sys.argv = [saved[0]]
    try:
        spec = importlib.util.spec_from_file_location(name, os.path.join(HERE, name + ".py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        sys.argv = saved


TL = load_tool("tick_ledger")
PA = load_tool("path_accounting")
Refuse = TL.Refuse


def sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read_json(path):
    with open(path, encoding="utf-8") as stream:
        return json.load(stream)


def read_registry(registry_path):
    entries = {}
    with open(registry_path, encoding="utf-8") as stream:
        for line_number, raw in enumerate(stream, 1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            fields = line.split()
            if len(fields) != 2:
                raise Refuse(f"registry line {line_number} must contain exactly key and path")
            key, relative = fields
            if key in entries:
                raise Refuse(f"registry key {key!r} is duplicated")
            entries[key] = relative
    return entries


def inside_root(root, path):
    root_real = os.path.realpath(root)
    path_real = os.path.realpath(path)
    if os.path.commonpath([root_real, path_real]) != root_real:
        raise Refuse(f"registered path escapes root: {path}")
    return path_real


def require_file(path, label):
    if not os.path.isfile(path) or os.path.getsize(path) == 0:
        raise Refuse(f"{label} is missing or empty: {path}")
    return path


def load_map(path):
    with open(path, encoding="utf-8") as stream:
        lines = stream.read().splitlines()
    try:
        rows = int(next(line for line in lines if line.startswith("height ")).split()[1])
        cols = int(next(line for line in lines if line.startswith("width ")).split()[1])
        start = lines.index("map") + 1
    except (StopIteration, ValueError, IndexError) as error:
        raise Refuse(f"invalid map header: {path}") from error
    grid = lines[start:start + rows]
    if len(grid) != rows or any(len(row) != cols for row in grid):
        raise Refuse(f"map dimensions do not match {rows}x{cols}: {path}")
    return grid, rows, cols


def resolve_instance(registry_path, root, key):
    entries = read_registry(registry_path)
    if key not in entries:
        raise Refuse(f"key {key!r} is absent from {registry_path}")
    relative = entries[key]
    instance_path = require_file(inside_root(root, os.path.join(root, relative)), "instance")
    instance = read_json(instance_path)
    base = os.path.dirname(instance_path)
    required = ("mapFile", "agentFile", "taskFile", "teamSize")
    missing = [field for field in required if field not in instance]
    if missing:
        raise Refuse(f"registered instance is missing {missing}")
    files = {}
    for field, label in (("mapFile", "map"), ("agentFile", "agent"),
                         ("taskFile", "task")):
        files[label] = require_file(
            inside_root(root, os.path.join(base, instance[field])), label)
    grid, rows, cols = load_map(files["map"])
    return {
        "key": key,
        "relative": relative,
        "path": instance_path,
        "instance": instance,
        "files": files,
        "grid": grid,
        "rows": rows,
        "cols": cols,
    }


def parse_one_provenance(log_path):
    require_file(log_path, "run log")
    with open(log_path, encoding="utf-8") as stream:
        lines = [line for line in stream if line.startswith("[PROV]")]
    if len(lines) != 1:
        raise Refuse(f"{log_path} contains {len(lines)} [PROV] lines; exactly one is required")
    provenance = TL.parse_prov(lines[0])
    for field in ("path", "inst_sha", "variant", "variant_sha", "map_sha", "task_sha", "agent_sha",
                  "dims", "seed", "src_commit", "src_dirty", "tasks", "timeouts", "arm"):
        if field not in provenance:
            raise Refuse(f"[PROV] is missing {field}")
    return provenance


def expect_equal(actual, expected, label):
    if str(actual) != str(expected):
        raise Refuse(f"{label} mismatch: provenance={actual!r}, actual={expected!r}")


def validate_run(instance, log_path, json_path):
    provenance = parse_one_provenance(log_path)
    require_file(json_path, "run json")
    expect_equal(provenance["json_sha"], sha256(json_path), "run json hash")
    run = read_json(json_path)
    expect_equal(provenance["agents"], run.get("teamSize"), "run fleet")
    expect_equal(provenance["horizon"], run.get("makespan"), "run horizon")
    expect_equal(provenance["key"], instance["key"], "key")
    expect_equal(provenance["path"], instance["relative"], "registered path")
    expect_equal(provenance["inst_sha"], sha256(instance["path"])[:12], "instance hash")
    variant_name = provenance["variant"]
    if os.path.basename(variant_name) != variant_name:
        raise Refuse("variant must be a basename, not a path")
    base_name = os.path.basename(instance["path"])
    base_stem = os.path.splitext(base_name)[0]
    if variant_name != base_name and not variant_name.startswith(base_stem + "_"):
        raise Refuse(f"variant {variant_name!r} is not derived from {base_name!r}")
    variant_path = require_file(
        inside_root(os.path.dirname(instance["path"]),
                    os.path.join(os.path.dirname(instance["path"]), variant_name)),
        "instance variant")
    expect_equal(provenance["variant_sha"], sha256(variant_path)[:12], "variant hash")
    variant = read_json(variant_path)
    for field in ("mapFile", "agentFile", "taskFile", "teamSize"):
        expect_equal(variant.get(field), instance["instance"].get(field), f"variant {field}")
    expect_equal(provenance["seed"], variant.get("delayConfig", {}).get("seed", "NA"),
                 "delay seed")
    expect_equal(provenance["map_sha"], sha256(instance["files"]["map"])[:12], "map hash")
    expect_equal(provenance["task_sha"], sha256(instance["files"]["task"])[:12], "task hash")
    expect_equal(provenance["agent_sha"], sha256(instance["files"]["agent"])[:12], "agent hash")
    expect_equal(provenance["dims"], f"{instance['rows']}x{instance['cols']}", "dimensions")
    expect_equal(provenance["agents"], instance["instance"]["teamSize"], "fleet")
    expect_equal(provenance["tasks"], run["numTaskFinished"], "completed tasks")
    if int(provenance["src_dirty"]) != 0:
        raise Refuse("source provenance is dirty")
    if int(provenance["timeouts"]) != 0:
        raise Refuse("entry timeout count is nonzero")
    for field in ("numPlannerErrors", "numScheduleErrors", "numEntryTimeouts"):
        if int(run.get(field, 0)) != 0:
            raise Refuse(f"{field} is nonzero")
    return provenance, run


def task_locations(run):
    tasks = {}
    for row in run["tasks"]:
        task_id, flat = int(row[0]), row[2]
        if len(flat) % 2 != 0:
            raise Refuse(f"task {task_id} has an odd coordinate vector")
        locations = [(int(flat[i]), int(flat[i + 1])) for i in range(0, len(flat), 2)]
        if task_id in tasks or not locations:
            raise Refuse(f"task {task_id} is duplicated or empty")
        tasks[task_id] = locations
    return tasks


def completed_tasks(run):
    task_sizes = {task_id: len(locs) for task_id, locs in task_locations(run).items()}
    completed = {}
    for tick, agent, task_id, sequence in run["events"]:
        if task_id in task_sizes and sequence >= task_sizes[task_id]:
            completed[task_id] = (int(tick), int(agent))
    if len(completed) != int(run["numTaskFinished"]):
        raise Refuse(
            f"completion events name {len(completed)} tasks but numTaskFinished="
            f"{run['numTaskFinished']}")
    return completed


def ownership_timeline(schedule, done, agent, ticks):
    entries = TL.parse_schedule(schedule, ticks)
    owner = [None] * ticks
    intervals = []
    for index, (start, task_id) in enumerate(entries):
        end = entries[index + 1][0] if index + 1 < len(entries) else ticks
        start = max(0, min(ticks, start))
        end = max(start, min(ticks, end))
        if task_id < 0:
            continue
        completion = done.get((agent, task_id))
        stop = min(end, completion) if completion is not None else end
        intervals.append((start, stop, task_id))
        for tick in range(start, stop):
            owner[tick] = task_id
    return owner, intervals


class DistanceCache:
    def __init__(self, grid):
        self.grid = grid
        self.rows = len(grid)
        self.cols = len(grid[0]) if grid else 0
        self.tables = OrderedDict()

    def table(self, goal):
        if goal in self.tables:
            self.tables.move_to_end(goal)
            return self.tables[goal]
        gr, gc = goal
        if not self.walkable(gr, gc):
            raise Refuse(f"task goal is not walkable: {goal}")
        distance = {goal: 0}
        queue = deque([goal])
        while queue:
            row, col = queue.popleft()
            for dr, dc in zip(PA.DR, PA.DC):
                nxt = (row + dr, col + dc)
                if self.walkable(*nxt) and nxt not in distance:
                    distance[nxt] = distance[(row, col)] + 1
                    queue.append(nxt)
        self.tables[goal] = distance
        if len(self.tables) > MAX_DISTANCE_TABLES:
            self.tables.popitem(last=False)
        return distance

    def walkable(self, row, col):
        return (0 <= row < self.rows and 0 <= col < self.cols
                and self.grid[row][col] not in "@T")

    def distance(self, start, goal):
        value = self.table(goal).get(start)
        if value is None:
            raise Refuse(f"no legal path from {start} to {goal}")
        return value


def replay_run(instance, run):
    required = ("actualPaths", "plannerPaths", "actualSchedule", "delayIntervals", "start")
    missing = [field for field in required if field not in run]
    if missing:
        raise Refuse(f"run json is missing {missing}")
    agents, ticks = int(run["teamSize"]), int(run["makespan"])
    if any(len(run[field]) != agents for field in required):
        raise Refuse("per-agent vectors do not match teamSize")
    actions = [TL.per_tick_actions(value) for value in run["actualPaths"]]
    planned = [TL.per_tick_actions(value) for value in run["plannerPaths"]]
    if any(len(row) != ticks for row in actions + planned):
        raise Refuse("actualPaths/plannerPaths length does not match makespan")

    done_by_agent = TL.completion_ticks(run)
    done_by_task = completed_tasks(run)
    tasks = task_locations(run)
    d = int(run.get("agentMaxCounter", 3))
    if d <= 0:
        raise Refuse("agentMaxCounter must be positive")
    positions = [[None] * (ticks + 1) for _ in range(agents)]
    owners = []
    intervals = []
    forward_by_task = defaultdict(int)
    forward_unassigned = 0
    total_forward = 0
    loss = {name: 0 for name in
            ("productive", "turning", "contended", "starved", "delayed", "idle")}
    assigned_turning = 0

    for agent in range(agents):
        owner, agent_intervals = ownership_timeline(
            run["actualSchedule"][agent], done_by_agent, agent, ticks)
        owners.append(owner)
        intervals.extend((agent, *entry) for entry in agent_intervals)
        row, col, orientation = run["start"][agent]
        orientation = PA.ORI[orientation]
        progress, committed = 0, None
        delayed = TL.delayed_ticks(run["delayIntervals"][agent])
        for tick, action in enumerate(actions[agent]):
            positions[agent][tick] = (row, col)
            planned_action = planned[agent][tick]
            task_id = owner[tick]
            if action not in "FRCW" or planned_action not in "FRCW":
                raise Refuse(f"agent {agent} tick {tick}: unknown action")
            if tick in delayed:
                if action != "W":
                    raise Refuse(f"agent {agent} tick {tick}: motion inside delay")
                loss["delayed"] += 1
            elif action == "F":
                loss["productive"] += 1
            elif action in "RC":
                loss["turning"] += 1
                if task_id is not None:
                    assigned_turning += 1
            elif task_id is None:
                loss["idle"] += 1
            elif planned_action in "FRC":
                loss["contended"] += 1
            else:
                loss["starved"] += 1

            if action in "FRC" and tick not in delayed:
                if committed is None:
                    committed = action
                elif committed != action:
                    raise Refuse(f"agent {agent} changed a committed action at tick {tick}")
                progress += 1
                if progress == d:
                    if action == "F":
                        row += PA.DR[orientation]
                        col += PA.DC[orientation]
                        if not (0 <= row < instance["rows"] and 0 <= col < instance["cols"]):
                            raise Refuse(f"agent {agent} left the map at tick {tick}")
                        if instance["grid"][row][col] in "@T":
                            raise Refuse(f"agent {agent} entered a wall at tick {tick}")
                        total_forward += 1
                        if task_id is None:
                            forward_unassigned += 1
                        else:
                            forward_by_task[task_id] += 1
                    elif action == "R":
                        orientation = (orientation + 1) % 4
                    else:
                        orientation = (orientation + 3) % 4
                    progress, committed = 0, None
        positions[agent][ticks] = (row, col)

    for tick in range(ticks + 1):
        occupied = [positions[agent][tick] for agent in range(agents)]
        if len(set(occupied)) != len(occupied):
            raise Refuse(f"two agents occupy one cell at tick boundary {tick}")

    total_ticks = sum(loss.values())
    tick_expected = agents * ticks
    forward_accounted = forward_unassigned + sum(forward_by_task.values())
    no_progress = assigned_turning + loss["contended"] + loss["starved"]
    return {
        "tasks": tasks,
        "completed": done_by_task,
        "positions": positions,
        "intervals": intervals,
        "forward_by_task": dict(forward_by_task),
        "total_forward_moves": total_forward,
        "loss_ticks": {**loss, "no_progress": no_progress},
        "forward_conservation": {
            "total": total_forward,
            "by_task": sum(forward_by_task.values()),
            "unassigned": forward_unassigned,
            "accounted": forward_accounted,
            "closes": total_forward == forward_accounted,
        },
        "tick_conservation": {
            "total": tick_expected,
            "accounted": total_ticks,
            "closes": tick_expected == total_ticks,
        },
    }


def reached_waypoints(run, task_id, before_tick):
    reached = 0
    for tick, _agent, event_task, sequence in run["events"]:
        if event_task == task_id and tick <= before_tick:
            reached = max(reached, int(sequence))
    return reached


def lower_bounds(instance, run, replay, cohort):
    cache = DistanceCache(instance["grid"])
    accepted_deadhead = defaultdict(int)
    assignment_count = defaultdict(int)
    for agent, start, _stop, task_id in replay["intervals"]:
        if task_id not in cohort:
            continue
        waypoints = replay["tasks"][task_id]
        reached = reached_waypoints(run, task_id, start)
        if reached >= len(waypoints):
            continue
        accepted_deadhead[task_id] += cache.distance(
            replay["positions"][agent][start], waypoints[reached])
        assignment_count[task_id] += 1

    service = {}
    for task_id in cohort:
        completion_tick, completion_agent = replay["completed"][task_id]
        candidates = [entry for entry in replay["intervals"]
                      if entry[0] == completion_agent and entry[3] == task_id
                      and entry[1] <= completion_tick]
        if not candidates:
            raise Refuse(f"completed task {task_id} has no accepted assignment interval")
        _agent, start, _stop, _task = max(candidates, key=lambda entry: entry[1])
        waypoints = replay["tasks"][task_id]
        reached = reached_waypoints(run, task_id, start)
        if reached >= len(waypoints):
            raise Refuse(f"task {task_id} was already complete when assigned")
        value = cache.distance(replay["positions"][completion_agent][start], waypoints[reached])
        for index in range(reached, len(waypoints) - 1):
            value += cache.distance(waypoints[index], waypoints[index + 1])
        service[task_id] = value
    return accepted_deadhead, assignment_count, service


def summarize(instance, run, replay, cohort):
    deadhead, assignments, service = lower_bounds(instance, run, replay, cohort)
    cohort_forward = sum(replay["forward_by_task"].get(task_id, 0) for task_id in cohort)
    cohort_service = sum(service.values())
    completed = len(replay["completed"])
    result = {
        "completed_tasks": completed,
        "cohort_tasks": len(cohort),
        "cohort_coverage": len(cohort) / completed if completed else 0.0,
        "cohort_forward_moves": cohort_forward,
        "cohort_service_lower_bound": cohort_service,
        "cohort_wasted_moves": cohort_forward - cohort_service,
        "accepted_deadhead": sum(deadhead.values()),
        "accepted_assignments": sum(assignments.values()),
        "total_forward_moves": replay["total_forward_moves"],
        "loss_ticks": replay["loss_ticks"],
        "forward_conservation": replay["forward_conservation"],
        "tick_conservation": replay["tick_conservation"],
    }
    if result["cohort_wasted_moves"] < 0:
        raise Refuse("cohort forward moves fall below the legal service lower bound")
    if not result["forward_conservation"]["closes"] or not result["tick_conservation"]["closes"]:
        raise Refuse("M1 conservation equation does not close")
    return result


def analyse_pair(registry_path, root, key, arm_a, arm_b):
    instance = resolve_instance(registry_path, root, key)
    prov_a, run_a = validate_run(instance, *arm_a)
    prov_b, run_b = validate_run(instance, *arm_b)
    identity_fields = ("key", "path", "inst_sha", "variant", "variant_sha", "map_sha", "task_sha",
                       "agent_sha", "dims", "agents", "seed", "horizon", "build", "bin_sha",
                       "src_commit")
    for field in identity_fields:
        if prov_a[field] != prov_b[field]:
            raise Refuse(f"arms disagree on {field}: {prov_a[field]!r} vs {prov_b[field]!r}")
    if task_locations(run_a) != task_locations(run_b):
        raise Refuse("arms do not contain the same task definitions")
    replay_a = replay_run(instance, run_a)
    replay_b = replay_run(instance, run_b)
    cohort = sorted(set(replay_a["completed"]) & set(replay_b["completed"]))
    if not cohort:
        raise Refuse("the arms have no common completed-task cohort")
    return {
        "key": key,
        "identity": {field: prov_a[field] for field in identity_fields},
        "cohort": {"task_ids": cohort, "tasks": len(cohort)},
        "a": summarize(instance, run_a, replay_a, set(cohort)),
        "b": summarize(instance, run_b, replay_b, set(cohort)),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--registry", required=True)
    parser.add_argument("--root", required=True)
    parser.add_argument("--key", required=True)
    parser.add_argument("--arm-a-log", required=True)
    parser.add_argument("--arm-a-json", required=True)
    parser.add_argument("--arm-b-log", required=True)
    parser.add_argument("--arm-b-json", required=True)
    args = parser.parse_args(argv)
    try:
        report = analyse_pair(
            args.registry, args.root, args.key,
            (args.arm_a_log, args.arm_a_json),
            (args.arm_b_log, args.arm_b_json),
        )
    except Refuse as error:
        print(f"REFUSED: {error}", file=sys.stderr)
        return 1
    print(json.dumps(report, sort_keys=True, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
