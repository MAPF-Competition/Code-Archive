#!/usr/bin/env python3
"""Map Flow Profiler — PR-1a: EXACT map-structure analysis for guidance design.

OFFLINE, map-only, zero solver impact (production byte-identical). It extracts
the STRUCTURAL bottlenecks of a .map — the cells where planner-side guidance
(lane direction / door / corridor / turn cost) has leverage — straight from the
grid graph, with NO trajectory reconstruction.

WHY map-only (not actualPaths): reconstructing per-cell flow from actualPaths is
the documented pitfall (memory project_congestion_dump_tool: "binary OccDump
exact; actualPaths reconstruction WRONG"). Under actionModel=MAPF_T with
agentMaxCounter>1 + delayIntervals, an RLE "F 21" is 21 TIMESTEPS (a move
completes every ~counter ticks, delay-extended), so naive replay desyncs. The
FLOW layer (hot directed edges / wait hotspots) therefore comes from the binary's
EXACT dumps (edge_usage.h EdgeUsage, stall_probe.h, excess_pressure.h sensor) in
PR-1b — joined onto this structural skeleton. This file ships the exact half now.

Outputs:
  map_structure.json   summary + degree histogram + classification
  bottleneck_cells.csv degree<=2 open cells (the guidance-leverage cells)
  deadend_cells.csv    degree==1 open cells
  narrow_passages.csv  1-wide straight corridors (E-W or N-S) — door/lane targets

Usage:
  scripts/map_flow_profiler.py --map example_problems/room.domain/maps/room-64-64-16.map --out results/flow/
  scripts/map_flow_profiler.py --self-test
"""
import argparse
import json
import os
import re
import sys

NBRS = ((1, 0), (-1, 0), (0, 1), (0, -1))

# EXACT per-cell stall, read from the binary's [STALL] dump (stall_probe.h,
# LORR_STALL_WIN) which uses env->curr_states (live pose) — NOT actualPaths
# reconstruction. Same regex as tools/congest_viz.py (single source of truth).
#   [STALL] t=<tick> a=<id> loc=(x,y) cell=<c> stuck=<ticks> door=<0|1> goal=(gx,gy)
# goal=(-1,-1) => unassigned (cap/idle) stall; goal>=0 => ASSIGNED (congestion).
STALL_RE = re.compile(
    r"\[STALL\]\s+t=(\d+)\s+a=(\d+)\s+loc=\((\d+),(\d+)\)\s+cell=(\d+)\s+"
    r"stuck=(\d+)\s+door=(\d+)\s+goal=\((-?\d+),(-?\d+)\)")


def parse_map(path):
    """Return (walls set of (x,y), h, w). '@' and 'T' are obstacles; x=col,y=row."""
    h = w = 0
    rows = []
    in_map = False
    with open(path) as f:
        for line in f:
            s = line.rstrip("\n")
            if s.startswith("height"):
                h = int(s.split()[1])
            elif s.startswith("width"):
                w = int(s.split()[1])
            elif s.startswith("map"):
                in_map = True
            elif in_map:
                rows.append(s)
    walls = set()
    for r, row in enumerate(rows[:h]):
        for c, ch in enumerate(row[:w]):
            if ch in "@T":
                walls.add((c, r))
    return walls, h, w


def is_open(x, y, walls, w, h):
    return 0 <= x < w and 0 <= y < h and (x, y) not in walls


def degree(x, y, walls, w, h):
    return sum(1 for dx, dy in NBRS if is_open(x + dx, y + dy, walls, w, h))


def narrow_axis(x, y, walls, w, h):
    """'EW' if a 1-wide east-west corridor (open L/R, walled U/D), 'NS' for the
    transpose, else '' — the cells where a one-way lane / door direction matters
    most (perpendicular movement is impossible)."""
    ew = (is_open(x - 1, y, walls, w, h) and is_open(x + 1, y, walls, w, h)
          and not is_open(x, y - 1, walls, w, h)
          and not is_open(x, y + 1, walls, w, h))
    ns = (is_open(x, y - 1, walls, w, h) and is_open(x, y + 1, walls, w, h)
          and not is_open(x - 1, y, walls, w, h)
          and not is_open(x + 1, y, walls, w, h))
    return "EW" if ew else ("NS" if ns else "")


def parse_stall_log(path):
    """Aggregate [STALL] lines into per-cell stall stats. Returns
    {cell: {obs, assigned, idle, door}} where obs = stall observations (one per
    stalled agent-tick), assigned = those with a real goal (CONGESTION), idle =
    goal=(-1,-1) (cap/starvation, NOT congestion), door = seen on a 1-wide cell."""
    cells = {}
    with open(path, errors="ignore") as f:
        for line in f:
            m = STALL_RE.search(line)
            if not m:
                continue
            cell = int(m.group(5))
            door = int(m.group(7))
            gx = int(m.group(8))
            d = cells.setdefault(cell, {"obs": 0, "assigned": 0, "idle": 0,
                                        "door": 0})
            d["obs"] += 1
            if gx >= 0:
                d["assigned"] += 1
            else:
                d["idle"] += 1
            d["door"] = max(d["door"], door)
    return cells


def analyze(map_path, stall_log=None):
    walls, h, w = parse_map(map_path)
    deg_hist = {0: 0, 1: 0, 2: 0, 3: 0, 4: 0}
    bottleneck, deadend, narrow = [], [], []
    n_open = 0
    deg_of = {}
    for y in range(h):
        for x in range(w):
            if (x, y) in walls:
                continue
            n_open += 1
            d = degree(x, y, walls, w, h)
            deg_hist[d] += 1
            cell = y * w + x
            deg_of[cell] = d
            if d <= 2:
                bottleneck.append((cell, x, y, d))
            if d == 1:
                deadend.append((cell, x, y))
            na = narrow_axis(x, y, walls, w, h)
            if na:
                narrow.append((cell, x, y, na))
    n_open = n_open or 1
    summary = {
        "map": os.path.basename(map_path),
        "grid": {"w": w, "h": h, "open_cells": n_open},
        "degree_histogram": deg_hist,
        "bottleneck_cells": len(bottleneck),
        "bottleneck_frac": round(len(bottleneck) / n_open, 4),
        "deadend_cells": len(deadend),
        "narrow_passages": len(narrow),
        "narrow_frac": round(len(narrow) / n_open, 4),
    }

    # FLOW layer (PR-1b): join the EXACT [STALL] dump onto the structural
    # skeleton. The decisive guidance signal is whether ASSIGNED stalls (real
    # congestion, not cap/idle) concentrate on degree<=2 / door cells — that is
    # where planner-side door/lane direction guidance has leverage.
    stall_rows = []
    if stall_log:
        cells = parse_stall_log(stall_log)
        a_tot = sum(c["assigned"] for c in cells.values()) or 1
        a_on_bottleneck = 0
        a_on_door = 0
        for cell, c in cells.items():
            deg = deg_of.get(cell, -1)
            if deg != -1 and deg <= 2:
                a_on_bottleneck += c["assigned"]
            if c["door"]:
                a_on_door += c["assigned"]
            stall_rows.append((cell, cell % w, cell // w, deg, c["obs"],
                               c["assigned"], c["idle"], c["door"]))
        stall_rows.sort(key=lambda r: -r[5])  # by assigned (congestion) desc
        summary["flow"] = {
            "stall_obs": sum(c["obs"] for c in cells.values()),
            "assigned_stall_obs": a_tot,
            "idle_stall_obs": sum(c["idle"] for c in cells.values()),
            "assigned_on_bottleneck_frac": round(a_on_bottleneck / a_tot, 4),
            "assigned_on_door_frac": round(a_on_door / a_tot, 4),
            "distinct_stall_cells": len(cells),
        }

    summary["structure_class"] = classify(summary)
    return summary, bottleneck, deadend, narrow, stall_rows, w


def classify(s):
    # When the EXACT flow dump is present, it DECIDES: assigned (real) stalls
    # concentrating on door/bottleneck cells => door/lane direction is the lever
    # (this is what catches room, whose chokes are few-but-critical and so are
    # invisible to the structure-only bottleneck_frac).
    flow = s.get("flow")
    if flow:
        if flow["assigned_on_door_frac"] >= 0.3 or \
                flow["assigned_on_bottleneck_frac"] >= 0.5:
            return ("CONFIRMED flow-bound at doors/chokes -> planner-side door+"
                    "lane direction guidance is the lever "
                    f"(assigned-on-door={flow['assigned_on_door_frac']}, "
                    f"on-bottleneck={flow['assigned_on_bottleneck_frac']})")
        if flow["idle_stall_obs"] > 2 * flow["assigned_stall_obs"]:
            return ("idle/cap-bound (most stalls are unassigned) -> cap / idle "
                    "dispersal, not congestion guidance")
        return ("flow diffuse (assigned stalls not choke-concentrated) -> lane "
                "direction / cap; door tokens unlikely to help")
    bf = s["bottleneck_frac"]
    nf = s["narrow_frac"]
    dead = s["deadend_cells"]
    if nf >= 0.15 or bf >= 0.4:
        return ("corridor/door-dominated -> planner-side door+corridor direction "
                "guidance is high-leverage (PR-1b flow dump confirms which)")
    if dead >= 0.02 * s["grid"]["open_cells"]:
        return "dead-end-heavy -> dead-end suppression + goal-in-deadend handling"
    if bf <= 0.1:
        return "open -> lane direction / cap (few structural choke cells)"
    return "mixed -> use PR-1b flow dump to localize the active chokes"


def write_csv(path, header, rows):
    with open(path, "w") as f:
        f.write(",".join(header) + "\n")
        for r in rows:
            f.write(",".join(str(x) for x in r) + "\n")


def emit(out_dir, summary, bottleneck, deadend, narrow, stall_rows=None):
    os.makedirs(out_dir, exist_ok=True)
    write_csv(os.path.join(out_dir, "bottleneck_cells.csv"),
              ["cell", "x", "y", "degree"], bottleneck)
    write_csv(os.path.join(out_dir, "deadend_cells.csv"),
              ["cell", "x", "y"], deadend)
    write_csv(os.path.join(out_dir, "narrow_passages.csv"),
              ["cell", "x", "y", "axis"], narrow)
    if stall_rows:
        write_csv(os.path.join(out_dir, "stall_hotspots.csv"),
                  ["cell", "x", "y", "degree", "obs", "assigned", "idle", "door"],
                  stall_rows[:100])
    with open(os.path.join(out_dir, "map_structure.json"), "w") as f:
        json.dump(summary, f, indent=2)


def self_test():
    import tempfile
    # 5x3 map: a 1-wide horizontal corridor through a wall band.
    #   row0: @@@@@
    #   row1: .....   (open corridor; ends are dead-ends, middle is EW-narrow)
    #   row2: @@@@@
    txt = "type octile\nheight 3\nwidth 5\nmap\n@@@@@\n.....\n@@@@@\n"
    with tempfile.NamedTemporaryFile("w", suffix=".map", delete=False) as f:
        f.write(txt)
        mp = f.name
    walls, h, w = parse_map(mp)
    assert (w, h) == (5, 3)
    assert len(walls) == 10                       # two 5-wide wall rows
    assert is_open(0, 1, walls, w, h) and not is_open(0, 0, walls, w, h)
    # (0,1) and (4,1) are dead-ends (degree 1: only one horizontal neighbor open);
    # (1,1),(2,1),(3,1) are EW-narrow degree-2 corridor cells.
    assert degree(0, 1, walls, w, h) == 1
    assert degree(2, 1, walls, w, h) == 2
    assert narrow_axis(2, 1, walls, w, h) == "EW"
    assert narrow_axis(0, 1, walls, w, h) == ""   # dead-end, not a through-corridor
    summary, bott, dead, narrow, stall_rows, _ = analyze(mp)
    assert summary["grid"]["open_cells"] == 5
    assert summary["bottleneck_cells"] == 5       # all 5 corridor cells degree<=2
    assert summary["deadend_cells"] == 2          # the two ends
    assert len(narrow) == 3                        # the 3 middle EW cells
    assert "corridor" in summary["structure_class"]
    assert stall_rows == []                        # no flow log -> empty

    # FLOW layer: a [STALL] log where assigned stalls pile on the door cell
    # (cell 7 = row1,col2, an EW door) must be CONFIRMED flow-bound at doors.
    stall_txt = (
        "[STALL] t=100 a=5 loc=(2,1) cell=7 stuck=9 door=1 goal=(4,1)\n"
        "noise line that should not match\n"
        "[STALL] t=101 a=6 loc=(2,1) cell=7 stuck=4 door=1 goal=(3,1)\n"
        "[STALL] t=101 a=9 loc=(1,1) cell=6 stuck=3 door=0 goal=(-1,-1)\n")  # idle
    with tempfile.NamedTemporaryFile("w", suffix=".log", delete=False) as f:
        f.write(stall_txt)
        lg = f.name
    cells = parse_stall_log(lg)
    assert cells[7]["assigned"] == 2 and cells[7]["door"] == 1
    assert cells[6]["idle"] == 1 and cells[6]["assigned"] == 0
    s2, _, _, _, srows, _ = analyze(mp, stall_log=lg)
    assert s2["flow"]["assigned_stall_obs"] == 2
    assert s2["flow"]["assigned_on_door_frac"] == 1.0      # both assigned on a door
    assert "CONFIRMED flow-bound at doors" in s2["structure_class"]
    assert srows[0][0] == 7 and srows[0][5] == 2           # top by assigned = door cell
    os.unlink(lg)
    os.unlink(mp)
    print("map_flow_profiler self-test: OK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map")
    ap.add_argument("--stall-log", help="run log with [STALL] lines "
                    "(LORR_STALL_WIN) — joins the EXACT flow layer (PR-1b)")
    ap.add_argument("--out", default="results/flow")
    ap.add_argument("--self-test", action="store_true")
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return
    if not a.map:
        ap.error("--map is required (or use --self-test)")
    summary, bottleneck, deadend, narrow, stall_rows, w = analyze(
        a.map, stall_log=a.stall_log)
    emit(a.out, summary, bottleneck, deadend, narrow, stall_rows)
    json.dump(summary, sys.stdout, indent=2)
    sys.stdout.write("\n")


if __name__ == "__main__":
    main()
