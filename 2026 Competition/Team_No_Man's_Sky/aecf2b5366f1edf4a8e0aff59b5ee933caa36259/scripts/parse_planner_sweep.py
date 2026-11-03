#!/usr/bin/env python3
"""Parse a planner-mode/op-inherit/STEP-period sweep from logs/benchmark_results_*.csv.

Answers three verification questions per (planner, mode, env) combo:
  1. correctness  — was the intended mode actually applied? (read from 'planner type')
  2. deadline     — does the solver finish in budget? (solve_ms_max vs plan budget)
  3. idling       — are agents productive, or waiting in vain? (wait_share + throughput)

Usage:
  python3 scripts/parse_planner_sweep.py [GLOB ...]
Default GLOB: logs/benchmark_results_*.csv
"""
import csv
import glob
import re
import sys
import statistics as st
from collections import defaultdict


def map_group(scenario: str) -> str:
    # tunnel-* and simple-* both report map type SIMPLE, so split by scenario name.
    sc = (scenario or "").lower()
    if sc.startswith("tunnel"):
        return "tunnel"
    if sc.startswith("simple"):
        return "simple"
    return "dense"  # maze-* / room-* / rand-*


def fnum(row, key, default=-1.0):
    try:
        v = row.get(key)
        if v is None or v == "":
            return default
        return float(v)
    except (ValueError, TypeError):
        return default


def combo_key(planner_type: str) -> str:
    # 'MSEPIBTX(3)[planner_mode=STEP]' -> base + the bracketed env tags
    base = re.sub(r"\[.*\]", "", planner_type).strip()
    tags = re.findall(r"\[([^\]]*)\]", planner_type)
    return base + (" [" + ",".join(tags) + "]" if tags else "")


def main(globs):
    files = []
    for g in globs:
        files.extend(glob.glob(g))
    if not files:
        print(f"no CSVs matched: {globs}", file=sys.stderr)
        return 1

    # combo -> group -> list of per-cell dicts
    data = defaultdict(lambda: defaultdict(list))
    for f in files:
        with open(f) as fh:
            for row in csv.DictReader(fh):
                pt = row.get("planner type", "")
                if not pt:
                    continue
                ck = combo_key(pt)
                grp = map_group(row.get("scenario", ""))
                # solve_ms: prefer dispatch, fall back to epibtx async telemetry
                solve_max = fnum(row, "planner.dispatch.solve_ms_max")
                if solve_max < 0:
                    solve_max = fnum(row, "planner.epibtx.solve_ms_max")
                calls = fnum(row, "planner.dispatch.calls")
                if calls < 0:
                    calls = fnum(row, "planner.epibtx.calls")
                data[ck][grp].append(dict(
                    scenario=row.get("scenario", ""),
                    finished=int(fnum(row, "finished tasks", 0)),
                    budget=fnum(row, "plan budget (ms)"),
                    exit=row.get("exit code", "").strip(),
                    perr=fnum(row, "planner errors", 0),
                    planner_ms=fnum(row, "avg planner time (ms)"),
                    solve_max=solve_max,
                    calls=calls,
                    wait=fnum(row, "planner.wait_share"),
                    empty=fnum(row, "planner.dispatch.empty_share"),
                ))

    GROUPS = ["simple", "tunnel", "dense"]
    combos = sorted(data.keys())
    # ---- throughput table ----
    print("=" * 110)
    print("THROUGHPUT (finished tasks, summed per map-group)")
    print("=" * 110)
    hdr = f"{'combo':<42}" + "".join(f"{g:>12}" for g in GROUPS) + f"{'TOTAL':>12}"
    print(hdr)
    print("-" * 110)
    for ck in combos:
        cells = data[ck]
        line = f"{ck:<42}"
        tot = 0
        for g in GROUPS:
            s = sum(c["finished"] for c in cells.get(g, []))
            tot += s
            line += f"{s:>12}"
        line += f"{tot:>12}"
        print(line)

    # ---- verification table ----
    print()
    print("=" * 110)
    print("VERIFICATION  (bad_exit / planner_errors / solve_ms_max / budget_viol / wait_share / planner_ms_avg / calls_avg)")
    print("  budget_viol = cells where solve_ms_max > plan_budget (only meaningful for synchronous modes DEFAULT/SYNC_STEP/TICK;")
    print("  STEP runs async across a multi-tick window so its solve_ms legitimately exceeds a single tick budget)")
    print("=" * 110)
    print(f"{'combo':<42}{'cells':>6}{'bad_exit':>9}{'perr_sum':>9}{'solve_max':>10}{'budget_viol':>12}{'wait_avg':>9}{'pms_avg':>9}{'calls_avg':>10}")
    print("-" * 110)
    for ck in combos:
        allc = [c for g in GROUPS for c in data[ck].get(g, [])]
        cells = len(allc)
        bad = sum(1 for c in allc if c["exit"] not in ("0", "0.0", ""))
        perr = sum(c["perr"] for c in allc if c["perr"] > 0)
        smaxv = [c["solve_max"] for c in allc if c["solve_max"] >= 0]
        smax = max(smaxv) if smaxv else -1
        viol = sum(1 for c in allc if c["solve_max"] >= 0 and c["budget"] > 0 and c["solve_max"] > c["budget"])
        waitv = [c["wait"] for c in allc if c["wait"] >= 0]
        wait = st.mean(waitv) if waitv else -1
        pmsv = [c["planner_ms"] for c in allc if c["planner_ms"] >= 0]
        pms = st.mean(pmsv) if pmsv else -1
        callsv = [c["calls"] for c in allc if c["calls"] >= 0]
        calls = st.mean(callsv) if callsv else -1
        print(f"{ck:<42}{cells:>6}{bad:>9}{int(perr):>9}{smax:>10.0f}{viol:>12}{wait:>9.3f}{pms:>9.3f}{calls:>10.0f}")
    return 0


if __name__ == "__main__":
    args = sys.argv[1:] or ["logs/benchmark_results_*.csv"]
    sys.exit(main(args))
