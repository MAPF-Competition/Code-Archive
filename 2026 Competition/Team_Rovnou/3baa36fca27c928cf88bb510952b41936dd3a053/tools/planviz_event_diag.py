#!/usr/bin/env python3
# Event-aligned path diagnosis for 2026 LoRR result JSONs (plan node M0,
# plans/PLANVIZ_REVIEW_CORRECTION_PLAN.md §4 M0 / §3.4).
#
# OBSERVATION tool only — it changes no planner behavior. For one selected
# agent and tick window it prints a per-event table with:
#   * current task ID and waypoint cursor (idx_next_loc equivalent,
#     reconstructed from events/tasks);
#   * goal-change ticks (waypoint k -> k+1) marked at the exact reach tick;
#   * exact BFS distance from the agent's current cell to its current target
#     at every goal change and at every tick where the distance delta changes
#     sign (reported as the TREND_PEAK/TREND_TROUGH extremum);
#   * the executed action suffix (F/R/C/W tick counts) since the previous row
#     plus window totals — reconstructed from actualPaths.
#
# Replay semantics follow the canonical decoder atlas/tools/path_accounting.py
# (derived from the writer, src/Simulator.cpp), not guesswork:
#   * actualPaths run-lengths are TICKS; runs merge across chunk boundaries;
#   * one primitive (F/R/C) completes after agentMaxCounter action ticks; the
#     counter is the AGENT's and carries across runs and waits;
#   * delayIntervals are half-open [lo, hi); a delayed tick does not advance
#     the counter;
#   * the chunk header repeats the agent's START state — it is not the state
#     at the chunk's first tick.
# The tool self-checks the replay: wall/out-of-bounds crossings and
# event-tick/waypoint position mismatches are reported as loud warnings.
#
# Known producer defect handled defensively (plan §3.1): TaskManager records
# the FIRST schedule assignment with an uninitialized member, so the first
# actual-schedule timestamp can be garbage. A first timestamp > makespan is
# treated as tick 0 WITH a warning; it is never silently dropped.
#
# Usage:
#   python3 tools/planviz_event_diag.py --json result.json --map maze.map \
#       --agent 11 [--from-tick 400] [--to-tick 600]

import argparse
import json
import re
import sys
from collections import deque

CHUNK = re.compile(r"\[\(\d+,\d+,\d+,\d+,\d+\):\(([^)]*)\)\]")
DR = [0, 1, 0, -1]  # E S W N
DC = [1, 0, -1, 0]
ORI = {"E": 0, "S": 1, "W": 2, "N": 3}
ACTIONS = ("F", "R", "C", "W")


def load_map(path):
    """Parses a LoRR .map file; '.' is free, everything else is blocked."""
    with open(path) as f:
        lines = f.read().splitlines()
    h = int(next(l for l in lines if l.startswith("height")).split()[1])
    w = int(next(l for l in lines if l.startswith("width")).split()[1])
    idx = lines.index("map") + 1
    grid = [row.ljust(w) for row in lines[idx:idx + h]]
    return grid, h, w


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def bfs_dist(grid, h, w, src):
    """Exact 4-neighbor BFS distances from src over free ('.') cells."""
    dist = {src: 0}
    queue = deque([src])
    while queue:
        r, c = queue.popleft()
        base = dist[(r, c)]
        for dr, dc in ((0, 1), (1, 0), (0, -1), (-1, 0)):
            nr, nc = r + dr, c + dc
            if (0 <= nr < h and 0 <= nc < w and grid[nr][nc] == "."
                    and (nr, nc) not in dist):
                dist[(nr, nc)] = base + 1
                queue.append((nr, nc))
    return dist


def parse_runs(path_str):
    """Decodes actualPaths into (action, ticks) runs, merged across chunks."""
    runs = []
    for match in CHUNK.finditer(path_str):
        for token in match.group(1).split(","):
            token = token.strip()
            if not token:
                continue
            parts = token.split()
            action = parts[0]
            n = int(parts[1]) if len(parts) > 1 else 1
            if runs and runs[-1][0] == action:
                runs[-1][1] += n
            else:
                runs.append([action, n])
    return runs


def per_tick_actions(path_str):
    """Expands the run-length encoding into one action per tick."""
    ticks = []
    for action, n in parse_runs(path_str):
        ticks.extend([action] * n)
    return ticks


def replay_positions(path_str, start, counter_max, grid, h, w, delays):
    """Replays one agent's walk; returns {tick: (row, col)}.

    pos[t] is the agent's cell BEFORE the action at tick t; the final state is
    recorded at tick len(actions).
    """
    pos, _ = _replay(path_str, start, counter_max, grid, h, w, delays)
    return pos


def _replay(path_str, start, counter_max, grid, h, w, delays):
    """Replay core; returns (pos, illegal_crossing_count)."""
    stalled = set()
    for lo, hi in delays:
        stalled.update(range(lo, hi))  # half-open [lo, hi)
    r, c, o = start
    pos = {}
    illegal = 0
    progress = 0
    t = 0
    for action in per_tick_actions(path_str):
        pos[t] = (r, c)
        if action in "FRC" and t not in stalled:
            progress += 1  # the counter is the agent's: it carries
            if progress == counter_max:
                progress = 0
                if action == "F":
                    r += DR[o]
                    c += DC[o]
                    if not (0 <= r < h and 0 <= c < w) or grid[r][c] != ".":
                        illegal += 1
                elif action == "R":
                    o = (o + 1) % 4
                elif action == "C":
                    o = (o + 3) % 4
        t += 1
    pos[t] = (r, c)
    return pos, illegal


def parse_schedule(sched_str, makespan):
    """Parses one actualSchedule string into [(tick, task)], with repairs.

    Known defect (plan §3.1): the first recorded timestamp may be garbage
    because the producer's member is uninitialized at initial assignment. A
    first timestamp > makespan is treated as tick 0 WITH a warning.
    """
    entries = []
    warnings = []
    if not sched_str:
        return entries, warnings
    for token in sched_str.split(","):
        token = token.strip()
        if not token:
            continue
        tick_s, task_s = token.split(":")
        entries.append((int(tick_s), int(task_s)))
    if entries and entries[0][0] > makespan:
        warnings.append(
            "garbage first schedule timestamp %d > makespan %d: treated as "
            "tick 0 (known producer defect, plan §3.1)"
            % (entries[0][0], makespan))
        entries[0] = (0, entries[0][1])
    return entries, warnings


def task_waypoints(task_locs):
    """Converts a flattened [r0,c0,r1,c1,...] list into (row, col) pairs."""
    return [(task_locs[i], task_locs[i + 1])
            for i in range(0, len(task_locs), 2)]


def _current_task(entries, tick):
    """Returns the task id (or None) assigned at `tick` per the schedule."""
    task = None
    for t, tid in entries:
        if t > tick:
            break
        task = tid
    return None if task == -1 else task


def diagnose(result, grid, h, w, agent, t0, t1):
    """Builds the per-event diagnosis for one agent over [t0, t1].

    Returns {"rows": [...], "totals": {F,R,C,W}, "warnings": [...]}.
    Row keys: kind, tick, task, cursor, target, bfs, manhattan, actions, note.
    """
    warnings = []
    makespan = result["makespan"]
    counter_max = int(result.get("agentMaxCounter", 1))
    delays = (result.get("delayIntervals") or [[]] * result["teamSize"])[agent]
    start = result["start"][agent]
    path_str = result["actualPaths"][agent]

    pos, illegal = _replay(
        path_str, (start[0], start[1], ORI[start[2]]), counter_max,
        grid, h, w, delays)
    if illegal:
        warnings.append(
            "replay ILLEGAL for agent %d: %d wall/out-of-bounds crossings — "
            "distances below are not trustworthy" % (agent, illegal))
    actions = per_tick_actions(path_str)

    entries, sched_warnings = parse_schedule(
        result["actualSchedule"][agent], makespan)
    warnings.extend(sched_warnings)

    tasks = {t[0]: task_waypoints(t[2]) for t in result["tasks"]}
    agent_events = sorted(
        [(e[0], e[2], e[3]) for e in result["events"] if e[1] == agent])

    # Self-check: at every event tick the replayed cell must equal the
    # reached waypoint (seq is the 1-based count of completed waypoints).
    for etick, etask, eseq in agent_events:
        wps = tasks.get(etask)
        if wps is None or eseq < 1 or eseq > len(wps):
            warnings.append(
                "event/position mismatch: event (t=%d task=%d seq=%d) does "
                "not index task waypoints" % (etick, etask, eseq))
            continue
        if etick in pos and pos[etick] != wps[eseq - 1]:
            warnings.append(
                "event/position mismatch at t=%d: replay %s != waypoint %s "
                "(task %d, waypoint %d)"
                % (etick, pos[etick], wps[eseq - 1], etask, eseq - 1))

    def cursor_at(task, tick):
        cur = 0
        for etick, etask, eseq in agent_events:
            if etick <= tick and etask == task:
                cur = max(cur, eseq)
        return cur

    def target_of(task, cursor):
        if task is None:
            return None
        wps = tasks.get(task, [])
        return wps[cursor] if cursor < len(wps) else None

    bfs_cache = {}

    def dist_to(cell, target):
        if cell is None or target is None:
            return None
        if target not in bfs_cache:
            bfs_cache[target] = bfs_dist(grid, h, w, target)
        return bfs_cache[target].get(cell)

    t1 = min(t1, max(pos))
    rows = []
    last_row_tick = [t0]

    def emit(kind, tick, task, cursor, target, bfs, note="",
             action_tick=None):
        # Action suffix = executed F/R/C/W ticks since the previous row.
        upto = tick if action_tick is None else action_tick
        counts = {a: 0 for a in ACTIONS}
        for t in range(max(last_row_tick[0], t0), min(upto, t1)):
            if t < len(actions):
                counts[actions[t]] += 1
        last_row_tick[0] = max(last_row_tick[0], min(upto, t1))
        rows.append({
            "kind": kind, "tick": tick, "task": task, "cursor": cursor,
            "target": target, "bfs": bfs,
            "manhattan": (manhattan(pos.get(tick), target)
                          if target is not None and pos.get(tick) is not None
                          else None),
            "actions": counts, "note": note,
        })

    # Trend state: distances to the CURRENT target; reset at target changes.
    trend = {"sign": 0, "prev_d": None, "attain_tick": None}

    def trend_reset(tick, d):
        trend["sign"] = 0
        trend["prev_d"] = d
        trend["attain_tick"] = tick

    def trend_step(tick, d):
        prev = trend["prev_d"]
        if d is None or prev is None:
            trend["prev_d"] = d
            trend["attain_tick"] = tick
            return
        if d == prev:
            return
        sign = 1 if d > prev else -1
        if trend["sign"] and sign != trend["sign"]:
            kind = "TREND_PEAK" if trend["sign"] > 0 else "TREND_TROUGH"
            emit(kind, trend["attain_tick"], task, cursor, target, prev,
                 note="distance extremum", action_tick=tick)
        trend["sign"] = sign
        trend["prev_d"] = d
        trend["attain_tick"] = tick

    task = _current_task(entries, t0)
    cursor = cursor_at(task, t0) if task is not None else 0
    target = target_of(task, cursor)
    d0 = dist_to(pos.get(t0), target)
    emit("WINDOW_START", t0, task, cursor, target, d0)
    trend_reset(t0, d0)

    sched_i = 0
    while sched_i < len(entries) and entries[sched_i][0] <= t0:
        sched_i += 1
    event_i = 0
    while event_i < len(agent_events) and agent_events[event_i][0] <= t0:
        event_i += 1

    for tick in range(t0 + 1, t1 + 1):
        # 1. Schedule transitions at this tick (assignment / -1 repair).
        while sched_i < len(entries) and entries[sched_i][0] == tick:
            new_task = entries[sched_i][1]
            sched_i += 1
            if new_task == -1:
                task, cursor, target = None, 0, None
                emit("UNASSIGN", tick, None, 0, None, None,
                     note="schedule -1")
                trend_reset(tick, None)
            else:
                task = new_task
                cursor = cursor_at(task, tick)
                target = target_of(task, cursor)
                d = dist_to(pos.get(tick), target)
                emit("ASSIGN", tick, task, cursor, target, d,
                     note="task %d assigned" % task)
                trend_reset(tick, d)
        # 2. Waypoint events at this tick (reach + goal change / finish).
        while event_i < len(agent_events) and agent_events[event_i][0] == tick:
            etick, etask, eseq = agent_events[event_i]
            event_i += 1
            wps = tasks.get(etask, [])
            reached = wps[eseq - 1] if 0 < eseq <= len(wps) else None
            emit("REACH", tick, etask, eseq - 1, reached,
                 dist_to(pos.get(tick), reached),
                 note="waypoint %d reached" % (eseq - 1))
            if etask == task:
                cursor = eseq
                target = target_of(task, cursor)
                if target is None:
                    emit("FINISH", tick, task, cursor, None, None,
                         note="task %d finished" % task)
                    trend_reset(tick, None)
                else:
                    d = dist_to(pos.get(tick), target)
                    emit("GOAL_CHANGE", tick, task, cursor, target, d,
                         note="waypoint %d -> %d" % (eseq - 1, eseq))
                    trend_reset(tick, d)
        # 3. Distance trend to the current target.
        trend_step(tick, dist_to(pos.get(tick), target))

    d_end = dist_to(pos.get(t1), target)
    emit("WINDOW_END", t1, task, cursor, target, d_end)

    totals = {a: 0 for a in ACTIONS}
    for t in range(t0, min(t1, len(actions))):
        totals[actions[t]] += 1

    return {"rows": rows, "totals": totals, "warnings": warnings}


def format_report(report, agent, t0, t1):
    lines = []
    for warning in report["warnings"]:
        lines.append("# WARNING: %s" % warning)
    lines.append("# agent=%d window=[%d,%d]" % (agent, t0, t1))
    header = ("%-6s %-12s %-5s %-4s %-9s %-4s %-4s %-16s %s"
              % ("tick", "kind", "task", "cur", "target", "bfs", "man",
                 "F/R/C/W since", "note"))
    lines.append(header)
    lines.append("-" * len(header))
    for row in report["rows"]:
        target = ("(%d,%d)" % row["target"]) if row["target"] else "-"
        acts = row["actions"]
        lines.append(
            "%-6d %-12s %-5s %-4s %-9s %-4s %-4s %-16s %s"
            % (row["tick"], row["kind"],
               row["task"] if row["task"] is not None else "-",
               row["cursor"], target,
               row["bfs"] if row["bfs"] is not None else "-",
               row["manhattan"] if row["manhattan"] is not None else "-",
               "F=%d R=%d C=%d W=%d" % (acts["F"], acts["R"], acts["C"],
                                        acts["W"]),
               row["note"]))
    totals = report["totals"]
    lines.append("window action totals: F=%d R=%d C=%d W=%d"
                 % (totals["F"], totals["R"], totals["C"], totals["W"]))
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Event-aligned path diagnosis for one agent of a 2026 "
                    "LoRR result JSON (observation tool, plan node M0).")
    parser.add_argument("--json", required=True, help="result JSON path")
    parser.add_argument("--map", required=True, help=".map file path")
    parser.add_argument("--agent", required=True, type=int, help="agent id")
    parser.add_argument("--from-tick", type=int, default=0)
    parser.add_argument("--to-tick", type=int, default=None)
    args = parser.parse_args(argv)

    with open(args.json) as f:
        result = json.load(f)
    grid, h, w = load_map(args.map)

    if not (0 <= args.agent < result["teamSize"]):
        print("ERROR: agent %d out of range [0, %d)"
              % (args.agent, result["teamSize"]))
        return 1
    t0 = args.from_tick
    t1 = args.to_tick if args.to_tick is not None else result["makespan"]
    if not (0 <= t0 < t1):
        print("ERROR: bad window [%d, %d]" % (t0, t1))
        return 1

    report = diagnose(result, grid, h, w, args.agent, t0, t1)
    print(format_report(report, args.agent, t0, t1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
