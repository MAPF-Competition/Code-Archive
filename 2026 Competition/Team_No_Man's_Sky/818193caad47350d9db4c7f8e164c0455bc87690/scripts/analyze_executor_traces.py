#!/usr/bin/env python3
"""Cross-map summary table for heavy-map executor traces.

Reads all *.ndjson in /tmp/trace_batch and prints a table:
  Map | Executor | window | N | GO% | STOP% | empty_staged% per_tick |
  empty_staged% after_plan (mean) | fw_blocked% | swap_detected (avg) |
  top STOP reasons.
"""

import json
import os
import sys
from collections import Counter, defaultdict
from pathlib import Path


def parse_one(path: Path):
    init = None
    plan = []
    tick = []
    stop_reasons = Counter()
    n_robot = 0
    blocked_max_per_agent: dict[int, int] = {}
    n_lines = 0
    bad_lines = 0
    with path.open("r") as f:
        for line in f:
            n_lines += 1
            line = line.strip()
            if not line:
                continue
            try:
                ev = json.loads(line)
            except Exception:
                bad_lines += 1
                continue
            t = ev.get("type")
            if t == "init":
                init = ev
            elif t == "plan":
                plan.append(ev)
            elif t == "tick":
                tick.append(ev)
            elif t == "robot":
                n_robot += 1
                if ev.get("command") == "STOP":
                    stop_reasons[ev.get("reason", "unknown")] += 1
                blk = ev.get("blocked", -1)
                if blk >= 0:
                    a = ev["agent"]
                    if blk > blocked_max_per_agent.get(a, -1):
                        blocked_max_per_agent[a] = blk
    return init, plan, tick, stop_reasons, n_robot, blocked_max_per_agent, n_lines, bad_lines


def fmt_top_reasons(stop_reasons: Counter, top_n: int = 3) -> str:
    total = sum(stop_reasons.values())
    if total == 0:
        return "—"
    top = stop_reasons.most_common(top_n)
    parts = [f"{r}:{100 * n / total:.1f}%" for r, n in top]
    return " ".join(parts)


def find_tasks_finished(scenario: str, executor: str, logs_dir: Path) -> int | None:
    if not logs_dir.exists():
        return None
    candidates = list(logs_dir.glob(f"out_{scenario}_*_{executor}*.json"))
    for p in candidates:
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
            v = data.get("numTaskFinished")
            if v is not None:
                return int(v)
        except (json.JSONDecodeError, OSError, ValueError):
            continue
    return None


def main(traces_dir: str, logs_dir: str = "logs"):
    files = sorted(Path(traces_dir).glob("*.ndjson"))
    logs_path = Path(logs_dir)
    rows = []
    for path in files:
        init, plan, tick, stop_reasons, n_robot, blocked_max, n_lines, bad = parse_one(path)
        if not init:
            continue
        n = init["agents_total"]
        executor = init["executor"]
        window = init["window_size"]
        max_counter = init["max_counter"]
        min_comm = init["min_comm"]
        rows_n = len(tick)
        if rows_n == 0:
            continue
        avg_go = sum(e["go"] for e in tick) / rows_n
        avg_stop = sum(e["stop"] for e in tick) / rows_n
        avg_fwblk = sum(e["fw_blocked"] for e in tick) / rows_n
        avg_swap = sum(e["swap_detected"] for e in tick) / rows_n
        avg_empty_tick = sum(e["empty_staged"] for e in tick) / rows_n
        avg_empty_plan = sum(e["empty_staged"] for e in plan) / max(1, len(plan))
        max_blk = max(blocked_max.values()) if blocked_max else 0
        p99_blk = 0
        if blocked_max:
            vals = sorted(blocked_max.values())
            p99_blk = vals[int(len(vals) * 0.99)] if vals else 0
        scenario = path.stem  # e.g. "fulfillB_SMART" / "trace_bos_DEFAULT"
        if scenario.startswith("trace_"):
            scenario = scenario[len("trace_"):]
        if "_" in scenario:
            map_name, _, _ = scenario.rpartition("_")
        else:
            map_name = scenario
        tasks_finished = find_tasks_finished(map_name, executor, logs_path)
        rows.append({
            "map": map_name,
            "executor": executor,
            "window": window,
            "max_counter": max_counter,
            "min_comm": min_comm,
            "N": n,
            "ticks": rows_n,
            "plan_rounds": len(plan),
            "tasks_finished": tasks_finished,
            "go_pct": 100 * avg_go / n,
            "stop_pct": 100 * avg_stop / n,
            "fwblk_pct": 100 * avg_fwblk / n,
            "swap_avg": avg_swap,
            "empty_tick_pct": 100 * avg_empty_tick / n,
            "empty_plan_pct": 100 * avg_empty_plan / n,
            "max_blocked": max_blk,
            "p99_blocked": p99_blk,
            "top_stop_reasons": fmt_top_reasons(stop_reasons, 3),
        })

    # Group by map for side-by-side compare
    by_map: dict[str, list] = defaultdict(list)
    for r in rows:
        by_map[r["map"]].append(r)

    # Header
    print(f"{'map':<10} {'exec':<8} {'win':>3} {'N':>6} {'mc':>3} {'tcks':>4} {'rnd':>3} "
          f"{'tasks':>6} "
          f"{'GO%':>5} {'STP%':>6} {'fwbl%':>6} {'swp':>4} "
          f"{'empT%':>6} {'empP%':>6} {'maxB':>5} {'p99B':>4}  top_stop_reasons")
    print("-" * 140)
    for m in sorted(by_map):
        for r in sorted(by_map[m], key=lambda x: x["executor"]):
            tasks = r["tasks_finished"] if r["tasks_finished"] is not None else "—"
            print(f"{r['map']:<10} {r['executor']:<8} {r['window']:>3} {r['N']:>6} "
                  f"{r['max_counter']:>3} {r['ticks']:>4} {r['plan_rounds']:>3} "
                  f"{str(tasks):>6} "
                  f"{r['go_pct']:>5.1f} {r['stop_pct']:>6.1f} {r['fwblk_pct']:>6.1f} "
                  f"{r['swap_avg']:>4.1f} "
                  f"{r['empty_tick_pct']:>6.1f} {r['empty_plan_pct']:>6.1f} "
                  f"{r['max_blocked']:>5} {r['p99_blocked']:>4}  {r['top_stop_reasons']}")
        # SMART vs DEFAULT delta
        if len(by_map[m]) == 2:
            d_row = next((x for x in by_map[m] if x["executor"] == "DEFAULT"), None)
            s_row = next((x for x in by_map[m] if x["executor"] == "SMART"), None)
            if d_row and s_row and d_row["tasks_finished"] and s_row["tasks_finished"]:
                d_t = d_row["tasks_finished"]
                s_t = s_row["tasks_finished"]
                delta_pct = 100.0 * (s_t - d_t) / max(1, d_t)
                marker = "+" if delta_pct >= 0 else ""
                print(f"  └─ SMART vs DEFAULT: tasks {d_t} -> {s_t} ({marker}{delta_pct:.1f}%); "
                      f"empT% {d_row['empty_tick_pct']:.1f} -> {s_row['empty_tick_pct']:.1f}; "
                      f"GO% {d_row['go_pct']:.1f} -> {s_row['go_pct']:.1f}")
        print()

    # Cross-map sorted by window_size for the SMART executor
    print()
    print("=== SMART per map, sorted by window ===")
    smart = sorted([r for r in rows if r["executor"] == "SMART"], key=lambda x: x["window"])
    print(f"{'map':<10} {'win':>3} {'N':>6} {'GO%':>5} {'STP%':>6} {'empT%':>6} "
          f"{'empP%':>6}  top_stop_reasons")
    for r in smart:
        print(f"{r['map']:<10} {r['window']:>3} {r['N']:>6} {r['go_pct']:>5.1f} "
              f"{r['stop_pct']:>6.1f} {r['empty_tick_pct']:>6.1f} {r['empty_plan_pct']:>6.1f}  "
              f"{r['top_stop_reasons']}")


if __name__ == "__main__":
    d = sys.argv[1] if len(sys.argv) > 1 else "/tmp/trace_batch"
    main(d)
