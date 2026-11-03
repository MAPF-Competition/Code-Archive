#!/usr/bin/env python3
"""snapshot_positions.py — extract whole-map agent positions at fixed ticks.

Pure post-processing of one output.json + its .map (no simulator re-run).
Dead-reckons every agent's (row,col) from `start` + `actualPaths` exactly like
congestion_dataset.py, then samples positions at ticks 0, stride, 2*stride, ...
Emits a tiny .npz (packed obstacle bitmap + per-snapshot int16 positions) that
is safe to pull off the farm and render locally with matplotlib/PIL.

Usage:
  python3 snapshot_positions.py out.json --map scene.map -o snaps.npz --stride 5000
"""
import argparse, json, re, sys
import numpy as np

_CHUNK = re.compile(r"\[\((\d+),(\d+),(\d+),(-?\d+),(\d+)\):\(([^)]*)\)\]")
_ORI = {"E": 0, "S": 1, "W": 2, "N": 3}
# per-tick symbol codes: F=forward 0, R=CR +1, C=CCR -1, W/T=wait 3
_SYM = {"F": 0, "R": 1, "C": 2, "W": 3, "T": 3}
_DROW_A = np.array([0, 1, 0, -1])   # 0=E 1=S 2=W 3=N
_DCOL_A = np.array([1, 0, -1, 0])


def parse_actions(path_str):
    """Concatenate every chunk body into one continuous per-token stream.
    Chunk headers are ignored: in this start-kit they all repeat chunk-0 state
    (Simulator.cpp indexes [0]), so position MUST be dead-reckoned continuously."""
    runs = []
    for m in _CHUNK.finditer(path_str):
        body = m.group(6).strip()
        if not body:
            continue
        for tok in body.split(","):
            tok = tok.strip()
            if not tok:
                continue
            p = tok.split()
            runs.append((p[0], int(p[1]) if len(p) > 1 else 1))
    return runs


def reconstruct_rowcol(start, path_str, makespan, mc):
    """Return per-tick row[t], col[t] over [0,makespan), faithful to
    ActionModel.result_state / Counter.tick:

      - the per-agent counter persists across ALL ticks and resets only when an
        action completes (every mc-th tick the action is actually progressing);
      - a W (wait/forced delay) PAUSES an in-progress action — the counter is
        held, not reset (result_state returns early on W when count>0).

    So a move/rotation completes at every mc-th *active* (non-W) tick, counted
    continuously over the whole stream. Resetting the phase per RLE token or per
    chunk boundary (the old bug) drops completions whenever an action spans a
    boundary or is paused, and agents drift into obstacles over time."""
    runs = parse_actions(path_str)
    # expand to a continuous per-tick symbol stream
    if runs:
        sym = np.concatenate([np.full(dur, _SYM.get(a, 3), dtype=np.int8)
                              for (a, dur) in runs])[:makespan]
    else:
        sym = np.empty(0, dtype=np.int8)
    L = sym.shape[0]
    rows = np.empty(makespan, dtype=np.int32)
    cols = np.empty(makespan, dtype=np.int32)
    o0 = _ORI.get(start[2], 0)
    if L:
        active = sym != 3                       # F/R/C progress the counter; W pauses
        ac = np.cumsum(active)                  # # active ticks up to & incl. t
        completion = active & (ac % mc == 0)    # every mc-th active tick completes
        rot = np.zeros(L, dtype=np.int64)
        rot[completion & (sym == 1)] = 1        # CR
        rot[completion & (sym == 2)] = -1       # CCR
        # orientation in effect at each tick = base + rotations completed so far
        # (rotation and forward completions never coincide within an episode,
        # so inclusive cumsum is correct at the forward ticks we read).
        orient = (o0 + np.cumsum(rot)) % 4
        fwd = completion & (sym == 0)
        drow = np.where(fwd, _DROW_A[orient], 0)
        dcol = np.where(fwd, _DCOL_A[orient], 0)
        rstep = np.cumsum(drow); cstep = np.cumsum(dcol)
        rows[:L] = start[0] + rstep
        cols[:L] = start[1] + cstep
        rfin = int(start[0] + rstep[-1]); cfin = int(start[1] + cstep[-1])
    else:
        rfin = start[0]; cfin = start[1]
    if L < makespan:                            # path ended: agent holds final cell
        rows[L:] = rfin; cols[L:] = cfin
    return rows, cols


def load_map(path):
    with open(path) as f:
        lines = f.read().splitlines()
    h = w = None; mi = 0
    for i, ln in enumerate(lines):
        if ln.startswith("height"): h = int(ln.split()[1])
        elif ln.startswith("width"): w = int(ln.split()[1])
        elif ln.strip() == "map": mi = i + 1; break
    grid = np.zeros((h, w), dtype=bool)  # True = obstacle
    for r in range(h):
        row = lines[mi + r]
        for c, ch in enumerate(row):
            if ch != '.' and ch != 'G' and ch != 'S':
                grid[r, c] = True
    return grid, h, w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("output_json")
    ap.add_argument("--map", required=True)
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--stride", type=int, default=5000)
    args = ap.parse_args()

    grid, H, W = load_map(args.map)
    print(f"[map] {H}x{W}  obstacles={int(grid.sum())} "
          f"({100*grid.mean():.1f}%)", file=sys.stderr)

    with open(args.output_json) as f:
        data = json.load(f)
    team = data["teamSize"]; makespan = data["makespan"]
    mc = data.get("agentMaxCounter", 1) or 1
    starts = data["start"]; apaths = data["actualPaths"]
    print(f"[run] team={team} makespan={makespan} max_counter={mc}",
          file=sys.stderr)

    ticks = list(range(0, makespan, args.stride))
    if ticks[-1] != makespan - 1:
        ticks.append(makespan - 1)
    ticks = np.array(ticks, dtype=np.int64)

    # positions[snapshot] = (team,2) int16
    rpos = np.full((len(ticks), team), -1, dtype=np.int16)
    cpos = np.full((len(ticks), team), -1, dtype=np.int16)
    for i in range(team):
        rr, cc = reconstruct_rowcol(starts[i], apaths[i], makespan, mc)
        rpos[:, i] = rr[ticks]; cpos[:, i] = cc[ticks]
        if (i + 1) % 2000 == 0:
            print(f"  ..{i+1}/{team}", file=sys.stderr)

    np.savez_compressed(
        args.out,
        obstacles=np.packbits(grid),  # unpack with shape (H,W)
        H=H, W=W, ticks=ticks, rpos=rpos, cpos=cpos,
        team=team, makespan=makespan)
    print(f"[done] {args.out}  snapshots={len(ticks)} at ticks {list(ticks)}",
          file=sys.stderr)


if __name__ == "__main__":
    main()
