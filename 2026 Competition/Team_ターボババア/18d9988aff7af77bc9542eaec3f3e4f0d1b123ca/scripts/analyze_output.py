#!/usr/bin/env python3
"""Parse a LoRR 2026 output JSON into a flat metrics dict.

Usage: analyze_output.py <output.json> [more.json ...]
Also importable: from analyze_output import analyze
"""
import json
import re
import sys

SEG_RE = re.compile(r"\[\((\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+)\):\(([^)]*)\)\]")
ACT_RE = re.compile(r"([FRCWT])\s*(\d+)")


def _wait_ticks_from_path(path_str):
    """Sum ticks spent in W across all RLE segments of one agent's actual path."""
    wait = 0
    total = 0
    for m in SEG_RE.finditer(path_str):
        for am in ACT_RE.finditer(m.group(6)):
            n = int(am.group(2))
            total += n
            if am.group(1) == "W":
                wait += n
    return wait, total


def analyze(path):
    with open(path) as f:
        d = json.load(f)
    out = {
        "file": path,
        "tasks": d.get("numTaskFinished", 0),
        "makespan": d.get("makespan", 0),
        "planner_errors": d.get("numPlannerErrors", 0),
        "schedule_errors": d.get("numScheduleErrors", 0),
        "entry_timeouts": d.get("numEntryTimeouts", 0),
        "team_size": d.get("teamSize", 0),
    }
    pt = d.get("plannerTimes")
    if pt:
        pts = sorted(pt)
        out["planner_time_mean"] = sum(pt) / len(pt)
        out["planner_time_p99"] = pts[min(len(pts) - 1, int(len(pts) * 0.99))]
    paths = d.get("actualPaths")
    delays = d.get("delayIntervals")
    if paths:
        waits = tot = 0
        for p in paths:
            w, t = _wait_ticks_from_path(p)
            waits += w
            tot += t
        out["wait_ticks"] = waits
        out["total_ticks"] = tot
        if delays is not None:
            own = sum(max(0, e - s + 1) for agent in delays for s, e in agent)
            out["own_delay_ticks"] = own
            out["excess_wait"] = waits - own
        if tot:
            out["idle_ratio"] = round(waits / tot, 4)
    return out


if __name__ == "__main__":
    for p in sys.argv[1:]:
        m = analyze(p)
        print(json.dumps(m, indent=None, separators=(",", ":")))
