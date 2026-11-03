#!/usr/bin/env python3
"""Analyze buffered per-agent micro traces (LORR_MICRO_AGENT_TRACE json).

Quantifies plan instability ("thrashing") that distinguishes TICK (re-plan every
tick, no commitment) from SYNC_STEP (re-plan per boundary, committed horizon):

  - changed_first: among FREE agents (cnt==0, i.e. able to start a new primitive)
    that did NOT move/rotate since the previous captured decision, how often the
    planner's first action flips between consecutive decisions. F<->W flips =
    the agent can't decide go-vs-yield (oscillation).
  - planned_wait_free: fraction of free-agent decisions that are W.
  - horizon_used: planned horizon length vs how much is executed before re-plan
    (TICK throws away depth-2/3).

Usage: scripts/analyze_micro_agent_trace.py logs/micro_agent_trace.*.json
"""
import json
import sys
import glob
from collections import defaultdict


def load(path):
    with open(path) as fh:
        return json.load(fh)


def analyze(doc):
    meta = doc["meta"]
    ticks = doc["ticks"]
    # per-agent timeline: list of (t, loc, ori, cnt, max, first, hor)
    timelines = defaultdict(list)
    for ts in ticks:
        t = ts["t"]
        for a in ts["agents"]:
            timelines[a["i"]].append(
                (t, a["loc"], a["ori"], a["cnt"], a["max"], a["first"], a["hor"])
            )

    changed_first = 0           # free + not-moved + first changed vs prev decision
    free_decisions = 0          # free + not-moved decision points (denominator)
    f_to_w = 0
    w_to_f = 0
    planned_wait_free = 0       # free decision with first == W
    free_total = 0              # all free decisions (denominator for planned_wait)
    hor_len_sum = 0
    hor_count = 0
    most_flips = (None, -1)     # (agent, flip_count) for an example timeline

    for agent, tl in timelines.items():
        flips = 0
        prev_first = None
        prev_locori = None
        for (t, loc, ori, cnt, mx, first, hor) in tl:
            if hor and hor != "(no_solver)":
                hor_len_sum += len(hor)
                hor_count += 1
            free = (cnt == 0)
            if free:
                free_total += 1
                if first == "W":
                    planned_wait_free += 1
            # oscillation: only meaningful when agent is free AND didn't move
            if free and prev_first is not None and prev_locori == (loc, ori):
                free_decisions += 1
                if first != prev_first:
                    changed_first += 1
                    flips += 1
                    if prev_first == "F" and first == "W":
                        f_to_w += 1
                    if prev_first == "W" and first == "F":
                        w_to_f += 1
            prev_first = first
            prev_locori = (loc, ori)
        if flips > most_flips[1]:
            most_flips = (agent, flips)

    return {
        "meta": meta,
        "n_ticks_captured": len(ticks),
        "free_decisions": free_decisions,
        "changed_first": changed_first,
        "changed_first_rate": changed_first / free_decisions if free_decisions else 0.0,
        "f_to_w": f_to_w,
        "w_to_f": w_to_f,
        "planned_wait_free_rate": planned_wait_free / free_total if free_total else 0.0,
        "avg_horizon_len": hor_len_sum / hor_count if hor_count else 0.0,
        "example_agent": most_flips[0],
        "timelines": timelines,
    }


def print_example(agent, tl, limit=40):
    print(f"  example agent {agent} (real_loc, ori, cnt/max, planner_first, horizon):")
    for (t, loc, ori, cnt, mx, first, hor) in tl[:limit]:
        print(f"    t={t:>4} loc={loc:>6} ori={ori} cnt={cnt}/{mx} first={first} hor={hor}")


def main(argv):
    paths = []
    for g in argv:
        paths.extend(sorted(glob.glob(g)))
    if not paths:
        print("no trace files matched", file=sys.stderr)
        return 1
    rows = []
    examples = {}
    for p in paths:
        try:
            doc = load(p)
        except Exception as ex:
            print(f"skip {p}: {ex}", file=sys.stderr)
            continue
        r = analyze(doc)
        m = r["meta"]
        key = f'{m["map"]}/{m["mode"]}(n={m["n"]},ac={m["action_cost"]})'
        rows.append((key, r))
        examples[key] = (r["example_agent"], r["timelines"].get(r["example_agent"], []))

    print("=" * 100)
    print(f'{"map/mode":<42}{"ticks":>7}{"free_dec":>9}{"chg_first":>10}{"chg_rate":>9}{"F->W":>6}{"W->F":>6}{"pwait":>7}{"avg_hor":>8}')
    print("-" * 100)
    for key, r in rows:
        print(f'{key:<42}{r["n_ticks_captured"]:>7}{r["free_decisions"]:>9}'
              f'{r["changed_first"]:>10}{r["changed_first_rate"]:>9.3f}'
              f'{r["f_to_w"]:>6}{r["w_to_f"]:>6}'
              f'{r["planned_wait_free_rate"]:>7.3f}{r["avg_horizon_len"]:>8.2f}')
    print()
    for key, (agent, tl) in examples.items():
        if agent is not None and tl:
            print(f"[{key}]")
            print_example(agent, tl)
            print()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
