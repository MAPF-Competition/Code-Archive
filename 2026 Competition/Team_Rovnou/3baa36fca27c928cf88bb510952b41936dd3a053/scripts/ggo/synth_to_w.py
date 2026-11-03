#!/usr/bin/env python3
"""field_synth -> .w bridge (docs/OFFLINE_ANNEAL_SMALLMAP_PLAN.md §1.5 OF-0b).

The offline critical path for the small-map MGGO lane: turn measured [FLOWSUM]
directional flow into a loadable Int4 guidance field (.w). This is the piece the
CMA/expand route CANNOT synthesize (expand_field only multiplies a template's
existing directions; template.d[d]==0 stays 0), so it is the base template every
downstream stage (Arm-S and CMA) depends on.

Pipeline:
  [FLOWSUM] log lines
    -> accumulate_flowsum   (canonical, peak-saturation observation per edge;
                             cumulative snapshots are NOT summed)
    -> field_synth.synthesize_penalties  (counterflow -> minority-direction
                             penalty; queue cells -> isotropic penalty)
    -> penalties_to_field   (penalty pair -> Int4 slot via get_d-consistent
                             edge_direction; queue -> all 4 slots; * calib)
    -> wformat.save_artifact (byte-exact LORRW001 .w)

Direction indices are byte-consistent with default_planner/utils.cpp get_d
(0=E,1=S,2=W,3=N) AND guarded against illegal (row-wrapping / non-adjacent)
edges, so a corrupt line cannot silently write a transposed penalty.

calib (a single scalar) maps field_synth's 0..255 additive penalties onto the
.w's int32 FW-flow magnitude scale; the Arm-S gate sweeps it in a 3-point
line-search against numTaskFinished (OF-1). Pure/deterministic; the outer probe
loop lives in the harness.
"""
from __future__ import annotations

import argparse
import os
import re
import sys

# field_synth.py lives one directory ABOVE the CMA pipeline (scripts/), so make
# the import path-aware whether invoked as a module or a script.
sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import wformat        # noqa: E402  (scripts/ggo/)
import field_synth    # noqa: E402  (scripts/)

_TUPLE_RE = re.compile(r"\((\d+),(\d+),(\d+),(\d+)\)")


def accumulate_flowsum(lines):
    """Parse many [FLOWSUM] lines into ONE EdgeFlow per physical edge.

    [FLOWSUM] is cumulative within a run and emits only the top-k edges per
    snapshot; different snapshots/probes surface different edges. Summing would
    double-count the cumulative snapshots, so we keep the single peak-saturation
    observation (max total flow) per canonical (lo,hi) edge, in canonical
    orientation (flow lo->hi, flow hi->lo). Deterministic: peak chosen by
    (total, f_lo_hi, f_hi_lo) and edges returned sorted.
    """
    best = {}
    for line in lines:
        if "[FLOWSUM]" not in line:
            continue
        for a, b, ab, ba in _TUPLE_RE.findall(line):
            a, b, ab, ba = int(a), int(b), int(ab), int(ba)
            if a == b:
                continue
            if a < b:
                lo, hi, f_lo_hi, f_hi_lo = a, b, ab, ba
            else:
                lo, hi, f_lo_hi, f_hi_lo = b, a, ba, ab
            key = (lo, hi)
            cand = (f_lo_hi + f_hi_lo, f_lo_hi, f_hi_lo)
            if key not in best or cand > best[key]:
                best[key] = cand
    edges = []
    for (lo, hi), (_total, f_lo_hi, f_hi_lo) in sorted(best.items()):
        edges.append(field_synth.EdgeFlow(a=lo, b=hi, ab=f_lo_hi, ba=f_hi_lo))
    return edges


def edge_direction(a, b, cols, rows):
    """Direction index for moving a->b, byte-consistent with get_d
    (0=E,1=S,2=W,3=N), or None if a->b is not a legal 4-neighbour step.

    get_d itself is (diff==1)?0:(diff==-1)?2:(diff==cols)?1:3 and assumes a valid
    move; here we ADD the adjacency guard (a row-wrap has diff +/-1 but is not
    East/West; an off-grid row step is not South/North) so a bad line is dropped
    rather than transposed.
    """
    diff = b - a
    if diff == 1:
        return 0 if (a % cols) != cols - 1 else None       # East, no row wrap
    if diff == -1:
        return 2 if (a % cols) != 0 else None               # West, no row wrap
    if diff == cols:
        return 1 if (a // cols) < rows - 1 else None         # South, on grid
    if diff == -cols:
        return 3 if (a // cols) > 0 else None                # North, on grid
    return None


def penalties_to_field(penalties, rows, cols, cells, calib=1):
    """Map field_synth penalties onto an Int4 field (list of [d0,d1,d2,d3]).

    Edge key (from,to): penalty on the direction-to-'to' slot of cell 'from'
    (discourages that move). Cell key ("cell",id): isotropic, all 4 slots.
    Illegal edge directions are skipped (the adjacency guard). All magnitudes
    scaled by calib.
    """
    field = [[0, 0, 0, 0] for _ in range(cells)]
    for key, value in penalties.items():
        mag = value * calib
        if isinstance(key[0], str):          # ("cell", id) -> isotropic
            cell = int(key[1])
            if 0 <= cell < cells:
                for d in range(4):
                    field[cell][d] += mag
            continue
        from_cell, to_cell = int(key[0]), int(key[1])
        if not (0 <= from_cell < cells):
            continue
        d = edge_direction(from_cell, to_cell, cols, rows)
        if d is None:                         # row-wrap / non-adjacent -> drop
            continue
        field[from_cell][d] += mag
    return field


def build_field(flowsum_lines, queue_cells, rows, cols, cells, *,
                counterflow_scale=1, queue_penalty=1, max_penalty=255, calib=1):
    """End-to-end: [FLOWSUM] lines + queue cells -> Int4 field."""
    edges = accumulate_flowsum(flowsum_lines)
    penalties = field_synth.synthesize_penalties(
        edges, queue_cells,
        counterflow_scale=counterflow_scale,
        queue_penalty=queue_penalty,
        max_penalty=max_penalty)
    return penalties_to_field(penalties, rows, cols, cells, calib=calib)


def _neighbours(cell, rows, cols):
    """4-neighbours of cell as (neighbour, dir_cell->nb, dir_nb->cell)."""
    r, c = cell // cols, cell % cols
    out = []
    if c < cols - 1:
        out.append((cell + 1, 0, 2))        # East:  a->0(E), b->2(W)
    if c > 0:
        out.append((cell - 1, 2, 0))        # West
    if r < rows - 1:
        out.append((cell + cols, 1, 3))     # South: a->1(S), b->3(N)
    if r > 0:
        out.append((cell - cols, 3, 1))     # North
    return out


def _component_count(rows, cols, walls, open_edge):
    cells = rows * cols
    seen = [False] * cells
    comps = 0
    for start in range(cells):
        if walls[start] or seen[start]:
            continue
        comps += 1
        stack = [start]
        seen[start] = True
        while stack:
            cur = stack.pop()
            for nb, da, db in _neighbours(cur, rows, cols):
                if walls[nb] or seen[nb]:
                    continue
                if open_edge(cur, da, nb, db):
                    seen[nb] = True
                    stack.append(nb)
    return comps


def connectivity_ok(field, rows, cols, walls, ban_threshold):
    """True iff the penalty field does not de-facto disconnect the free graph.

    A SOFT additive field never truly bans a move (A*/PIBT can still pay the
    cost), so the guard models "de-facto banned" as penalty >= ban_threshold and
    keeps an UNDIRECTED edge open when AT LEAST ONE direction is below threshold
    (a one-way lane is fine; only banning BOTH directions severs the corridor).
    This is the parametrized generalization of lane_field.h components_match
    whose hardcoded kAgainst=10 is meaningless for an additive int32 field.
    Compares component count WITH the field against the walls-only baseline.
    """
    base = _component_count(rows, cols, walls, lambda a, da, b, db: True)

    def open_field(a, da, b, db):
        return field[a][da] < ban_threshold or field[b][db] < ban_threshold

    return _component_count(rows, cols, walls, open_field) <= base


def parse_map_walls(path):
    """Parse a .map -> (rows, cols, walls[cell]) with obstacle = '@' or 'T'
    (Grid.cpp:60 convention; ./E/S/G are all free)."""
    with open(path) as f:
        lines = f.read().splitlines()
    rows = int(lines[1].split()[1])
    cols = int(lines[2].split()[1])
    grid = lines[4:4 + rows]
    walls = [1 if ch in "@T" else 0 for row in grid for ch in row]
    return rows, cols, walls


def main(argv=None):
    ap = argparse.ArgumentParser(description="field_synth -> .w bridge (OF-0b)")
    ap.add_argument("--flowsum", required=True,
                    help="log file containing [FLOWSUM] lines (accumulated)")
    ap.add_argument("--rows", type=int, required=True)
    ap.add_argument("--cols", type=int, required=True)
    ap.add_argument("--cells", type=int, default=None,
                    help="defaults to rows*cols")
    ap.add_argument("--out", required=True, help="output .w path")
    ap.add_argument("--calib", type=int, default=1,
                    help="scalar mapping 0..255 penalties -> FW-flow magnitude")
    ap.add_argument("--queue-cells", default="",
                    help="comma/space separated cell ids for isotropic penalty")
    ap.add_argument("--counterflow-scale", type=int, default=1)
    ap.add_argument("--queue-penalty", type=int, default=1)
    ap.add_argument("--max-penalty", type=int, default=255)
    ap.add_argument("--bucket", type=int, default=0)
    ap.add_argument("--map", default=None,
                    help="optional .map to run the connectivity guard against")
    ap.add_argument("--ban-threshold", type=int, default=1_000_000,
                    help="penalty >= this counts as a de-facto direction ban")
    a = ap.parse_args(argv)
    cells = a.cells if a.cells is not None else a.rows * a.cols
    with open(a.flowsum) as f:
        lines = f.readlines()
    queue = field_synth.parse_queue_cells(a.queue_cells)
    field = build_field(lines, queue, a.rows, a.cols, cells,
                        counterflow_scale=a.counterflow_scale,
                        queue_penalty=a.queue_penalty,
                        max_penalty=a.max_penalty, calib=a.calib)
    if a.map is not None:
        mrows, mcols, walls = parse_map_walls(a.map)
        if (mrows, mcols) != (a.rows, a.cols):
            raise SystemExit(f"map dims {mrows}x{mcols} != {a.rows}x{a.cols}")
        if not connectivity_ok(field, a.rows, a.cols, walls, a.ban_threshold):
            raise SystemExit("[SYNTH_TO_W] connectivity guard FAILED "
                             "(field de-facto disconnects the map) -> not written")
    wformat.save_artifact(a.out, a.rows, a.cols, cells, field, bucket=a.bucket)
    nz = sum(1 for c in field for v in c if v)
    print(f"[SYNTH_TO_W] wrote {a.out} cells={cells} nonzero_slots={nz} "
          f"calib={a.calib} bucket={a.bucket}")


if __name__ == "__main__":
    main()
