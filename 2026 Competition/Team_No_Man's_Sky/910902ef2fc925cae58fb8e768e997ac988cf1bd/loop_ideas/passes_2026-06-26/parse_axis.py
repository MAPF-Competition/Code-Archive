#!/usr/bin/env python3
"""Roll up benchmark CSV by (map-group x sweep-axis).

The env-sweep value is encoded in the "planner type" column as a bracket tag, e.g.
  EPIBTX(3)[depth=4]                       -> axis 'depth' = 4
  EPIBTX_LNS(3)[LORR_EPIBTX_SINGLE_PASS=1] -> axis = 1
  EPIBTX_LNS(3)[LORR_LNS_DOUBLE_BASE=1]    -> axis = 1
The (N) paren is the COMPILED default depth (always 3) — do NOT use it for depth.

Usage:
  parse_axis.py <csv> [axis_key]
    axis_key default 'depth'. Pass e.g. SINGLE_PASS / DOUBLE_BASE to match that tag.
"""
import csv, re, sys
from collections import defaultdict

CSV = sys.argv[1]
AXIS = sys.argv[2] if len(sys.argv) > 2 else "depth"

COL = {  # 1-based header positions -> 0-based
    "scenario": 1, "planner": 5, "finished": 13, "throughput": 14,
    "avg_planner_ms": 29, "sched_err": 31, "exit": 35, "stuck": 39,
    "wait_share": 45, "recursion": 48, "lns_sweeps": 51, "solve_ms": 54,
}

def group_of(scn: str) -> str:
    if scn.startswith("simple"): return "simple"
    if scn.startswith("tunnel"): return "tunel"
    return "dense"  # maze/room/rand

def axis_val(planner: str):
    # match AXIS=VALUE anywhere in the tag (tag may carry multiple comma-separated
    # env-sweep axes, e.g. "[depth=4, LORR_PLANNER_MODE=SYNC_STEP]")
    m = re.search(rf"{re.escape(AXIS)}=([0-9.]+)", planner)
    if m: return m.group(1)
    m = re.search(r"depth=([0-9]+)", planner)
    return m.group(1) if m else "base"

def fnum(x):
    try: return float(x)
    except Exception: return None

rows = []
with open(CSV, newline="") as fh:
    r = csv.reader(fh)
    header = next(r)
    for row in r:
        if len(row) <= COL["solve_ms"]: continue
        rows.append(row)

# bucket[(group, axis)] -> aggregates ; also ALL pseudo-group
agg = defaultdict(lambda: {"finished":0.0,"thr":0.0,"n":0,"solve_ms":[],"rec":[],
                            "wait":[],"lns":[],"sched_err":0.0,"bad_exit":0,"stuck":[]})
axes = set()
for row in rows:
    g = group_of(row[COL["scenario"]])
    a = axis_val(row[COL["planner"]]); axes.add(a)
    for key in [(g, a), ("ALL", a)]:
        d = agg[key]
        fin = fnum(row[COL["finished"]]) or 0.0
        d["finished"] += fin
        d["thr"] += fnum(row[COL["throughput"]]) or 0.0
        d["n"] += 1
        for nm, ci in [("solve_ms","solve_ms"),("rec","recursion"),("wait","wait_share"),
                        ("lns","lns_sweeps"),("stuck","stuck")]:
            v = fnum(row[COL[ci]])
            if v is not None: d[nm].append(v)
        d["sched_err"] += fnum(row[COL["sched_err"]]) or 0.0
        if (row[COL["exit"]].strip() not in ("0","0.0","")): d["bad_exit"] += 1

def mean(xs): return sum(xs)/len(xs) if xs else float("nan")

axes_sorted = sorted(axes, key=lambda x: (float(x) if re.match(r"^[0-9.]+$", x) else 1e9, x))
groups = ["simple","tunel","dense","ALL"]
print(f"CSV={CSV}  axis={AXIS}  axes={axes_sorted}")
print(f"\n{'group':7} {'axis':>5} {'finished':>9} {'thr':>7} {'solveMs':>8} {'recursn':>8} "
      f"{'lnsSwp':>7} {'wait':>6} {'schErr':>6} {'badExit':>7} {'cells':>5}")
for g in groups:
    for a in axes_sorted:
        if (g,a) not in agg: continue
        d = agg[(g,a)]
        print(f"{g:7} {a:>5} {d['finished']:>9.0f} {d['thr']:>7.2f} {mean(d['solve_ms']):>8.1f} "
              f"{mean(d['rec']):>8.1f} {mean(d['lns']):>7.1f} {mean(d['wait']):>6.3f} "
              f"{d['sched_err']:>6.0f} {d['bad_exit']:>7} {d['n']:>5}")
    print()

# Δ% vs smallest axis (within each group)
base_axis = axes_sorted[0]
print(f"Δ finished vs axis={base_axis} (within group):")
for g in groups:
    if (g, base_axis) not in agg: continue
    b = agg[(g,base_axis)]["finished"]
    deltas = []
    for a in axes_sorted:
        if (g,a) not in agg: continue
        f = agg[(g,a)]["finished"]
        deltas.append(f"d{a}:{(f-b)/b*100:+.1f}%" if b else f"d{a}:n/a")
    print(f"  {g:7} (base={b:.0f})  " + "  ".join(deltas))
