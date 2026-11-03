#!/usr/bin/env python3
"""
congestion_dataset.py — Option 3 (learned congestion prediction) dataset builder.

Pure post-processing of a single output.json (outputScreen<=1). NO simulator
re-run, NO scheduler instrumentation. Everything is reconstructed from `start`
+ `actualPaths` (dead-reckoned, because the chunk headers repeat chunk-0 state),
classified per agent-tick the same way analyze_run.py does, then aggregated into
a (time-window, spatial-region) grid.

For each (window w, region r) cell we record:
  density      mean agents present in r during w
  move_frac    fraction of agent-ticks in r that were productive moves (FW)
  rotate_frac  fraction that were rotation overhead
  blocked_frac fraction that were blocked_wait  (CONGESTION signal)
  idle_frac    fraction that were idle_unassigned (scheduler starvation)
  inflow       agents entering r during w
  outflow      agents leaving r during w

The LABEL for a row is the SAME region's blocked_frac H windows in the future.
The point of the prototype is to test whether (w-state of r and its neighbours)
predicts (w+H congestion of r) materially better than the naive "it'll be what
it is now" persistence baseline. That gap is the only thing worth modelling.

Output: a compact .npz (features X, labels y, column names, the naive baseline
prediction y_naive, plus per-row (window,region) ids). Tiny — safe to pull off
the farm even when the source json is ~1 GB.

Usage:
  python3 utils/congestion_dataset.py output.json -o ds.npz \
      --block 16 --win 100 --horizon 3 --tick-stride 1
"""
import argparse
import json
import re
import sys
import bisect
import numpy as np

# actualPaths chunk: [(startstep,row,col,orient,counter):(F 10,W 3,...)]
_CHUNK = re.compile(r"\[\((\d+),(\d+),(\d+),(-?\d+),(\d+)\):\(([^)]*)\)\]")
# orientation: 0=E(+col) 1=S(+row) 2=W(-col) 3=N(-row)  (ActionModel.cpp moves[])
_ORI = {"E": 0, "S": 1, "W": 2, "N": 3}
_DROW = {0: 0, 1: 1, 2: 0, 3: -1}
_DCOL = {0: 1, 1: 0, 2: -1, 3: 0}

# bucket codes (per tick)
MOVE, ROTATE, FORCED, IDLE, BLOCKED = 0, 1, 2, 3, 4


def parse_actions(path_str):
    """[(action_char, duration_ticks)] in order for one agent."""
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


def parse_schedule(s):
    pts = []
    if not s:
        return pts
    for tok in s.split(","):
        t, tid = tok.split(":")
        pts.append((int(t), int(tid)))
    pts.sort()
    return pts


# action char -> code for vectorisation; W/T -> -1 (wait, classified later)
_ACT = {"F": MOVE, "R": ROTATE, "C": ROTATE, "W": -1, "T": -1}
_DROW_A = np.array([0, 1, 0, -1])   # by orientation 0=E 1=S 2=W 3=N
_DCOL_A = np.array([1, 0, -1, 0])


def reconstruct_agent(start, path_str, delays, makespan, max_counter):
    """Dead-reckon one agent, fully vectorised. Returns per-tick int arrays over
    [0,makespan): row[t], col[t], code[t] (MOVE/ROTATE/FORCED/IDLE/BLOCKED; waits
    left as -1 here), plus delay start/end lists.

    Counter model (matches ActionModel multi-tick actions): each RLE run is one
    logical action stream with a FRESH counter; a cell-step / rotation COMPLETES
    every `max_counter` ticks within the run, taking effect on the NEXT tick.
    Leftover ticks (dur % max_counter) are an in-flight action with no effect."""
    mc = max_counter
    runs = parse_actions(path_str)
    # per-tick action code and a per-run-local counter (resets each run)
    acts, locc = [], []
    for (a, dur) in runs:
        code = _ACT.get(a, -1)
        acts.append(np.full(dur, code, dtype=np.int8))
        locc.append(np.arange(dur, dtype=np.int64) % mc)
    if acts:
        act = np.concatenate(acts)[:makespan]
        local = np.concatenate(locc)[:makespan]
    else:
        act = np.empty(0, dtype=np.int8)
        local = np.empty(0, dtype=np.int64)
    L = act.shape[0]
    rows = np.empty(makespan, dtype=np.int32)
    cols = np.empty(makespan, dtype=np.int32)
    kind = np.full(makespan, -1, dtype=np.int8)
    if L:
        kind[:L] = act
    # completion at ticks where the per-run counter wraps (local == mc-1)
    completion = (local == mc - 1)
    # rotation deltas (CR=+1 only for 'R', CCR=-1 for 'C'); but ROTATE code lost
    # the R/C distinction, so recompute from runs directly.
    rot = np.zeros(L, dtype=np.int64)
    mv = np.zeros(L, dtype=np.int64)
    pos = 0
    for (a, dur) in runs:
        seg = slice(pos, min(pos + dur, L))
        n = seg.stop - seg.start
        if n <= 0:
            break
        comp = completion[seg]
        if a == "R":
            rot[seg] = np.where(comp, 1, 0)
        elif a == "C":
            rot[seg] = np.where(comp, -1, 0)
        elif a == "F":
            mv[seg] = np.where(comp, 1, 0)
        pos += dur
        if pos >= L:
            break
    o0 = _ORI.get(start[2], 0)
    # orientation at each tick: base + cumulative rotations that completed BEFORE
    # this tick (shift by 1 so a completion affects the next tick onward).
    rot_shift = np.zeros(L, dtype=np.int64)
    if L:
        rot_shift[1:] = np.cumsum(rot)[:-1]
    orient = (o0 + rot_shift) % 4
    # movement: a completed FW steps in the orientation held DURING that tick,
    # taking effect next tick.
    drow = _DROW_A[orient] * mv
    dcol = _DCOL_A[orient] * mv
    rstep = np.zeros(L, dtype=np.int64)
    cstep = np.zeros(L, dtype=np.int64)
    if L:
        rstep[1:] = np.cumsum(drow)[:-1]
        cstep[1:] = np.cumsum(dcol)[:-1]
    rfin = start[0] + (rstep[-1] if L else 0)
    cfin = start[1] + (cstep[-1] if L else 0)
    if L:
        rows[:L] = start[0] + rstep
        cols[:L] = start[1] + cstep
    # tail (path shorter than makespan): hold final cell, waits
    if L < makespan:
        rows[L:] = rfin
        cols[L:] = cfin
    dints = sorted(delays) if delays else []
    dstarts = [iv[0] for iv in dints]
    dends = [iv[1] for iv in dints]
    return rows, cols, kind, dstarts, dends


def classify_waits(kind, dstarts, dends, sched_pts, makespan):
    """Vectorised: turn -1 (wait) ticks into FORCED / IDLE / BLOCKED with
    analyze_run priority forced_delay > idle_unassigned > blocked_wait."""
    wait = (kind == -1)
    if not wait.any():
        return kind
    t = np.nonzero(wait)[0]
    # forced: t in [start,end)
    forced = np.zeros(t.shape, dtype=bool)
    if dstarts:
        ds = np.asarray(dstarts)
        de = np.asarray(dends)
        j = np.searchsorted(ds, t, side="right") - 1
        ok = j >= 0
        forced[ok] = t[ok] < de[j[ok]]
    # assigned task at t
    if sched_pts:
        ss = np.asarray([s for s, _ in sched_pts])
        sv = np.asarray([v for _, v in sched_pts])
        k = np.searchsorted(ss, t, side="right") - 1
        task = np.where(k >= 0, sv[np.clip(k, 0, len(sv) - 1)], -1)
        unassigned = (task == -1)
    else:
        unassigned = np.ones(t.shape, dtype=bool)  # no sched -> all idle
    out = np.where(forced, FORCED, np.where(unassigned, IDLE, BLOCKED))
    kind[t] = out.astype(np.int8)
    return kind


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("output_json")
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--block", type=int, default=16, help="region side in cells")
    ap.add_argument("--win", type=int, default=100, help="time window in ticks")
    ap.add_argument("--horizon", type=int, default=3, help="predict H windows ahead")
    ap.add_argument("--tick-stride", type=int, default=1,
                    help="sample every k-th tick (speed/mem for huge runs)")
    ap.add_argument("--max-agents", type=int, default=0,
                    help="cap agents for a quick smoke (0=all)")
    ap.add_argument("--dump-grid", action="store_true",
                    help="also save full per-(win,region) grids for horizon sweeps")
    args = ap.parse_args()

    with open(args.output_json) as f:
        data = json.load(f)
    team = data["teamSize"]
    makespan = data["makespan"]
    mc = data.get("agentMaxCounter", 1) or 1
    starts = data["start"]
    apaths = data["actualPaths"]
    asched = data.get("actualSchedule", [])
    delays = data.get("delayIntervals", [])
    have_sched = len(asched) == team
    have_delay = len(delays) == team
    n_ag = team if args.max_agents <= 0 else min(team, args.max_agents)

    nwin = (makespan + args.win - 1) // args.win
    # region grid bounds inferred from observed positions (pass 1 light: use start
    # extents then grow). Simpler: assume map within max row/col over starts +/-.
    # We grow dynamically with a dict-less fixed grid after a cheap bound scan.
    maxr = max(s[0] for s in starts[:n_ag])
    maxc = max(s[1] for s in starts[:n_ag])

    # accumulators, grown lazily after we know true extents from reconstruction.
    # First reconstruct all agents (store compactly), tracking extents.
    print(f"[reconstruct] team={team} use={n_ag} makespan={makespan} "
          f"max_counter={mc} win={args.win} block={args.block} H={args.horizon}",
          file=sys.stderr)

    recon = []  # (rows, cols, kind)
    for i in range(n_ag):
        rr, cc, kk, ds, de = reconstruct_agent(
            starts[i], apaths[i], delays[i] if have_delay else [],
            makespan, mc)
        sp = parse_schedule(asched[i]) if have_sched else []
        # clamp garbage initial timestamps (start-kit bug)
        if sp:
            sp = sorted((0 if (t < 0 or t > makespan) else t, v) for t, v in sp)
        classify_waits(kk, ds, de, sp, makespan)
        recon.append((rr, cc, kk))
        maxr = max(maxr, int(rr.max()))
        maxc = max(maxc, int(cc.max()))
        if (i + 1) % 2000 == 0:
            print(f"  ..{i+1}/{n_ag}", file=sys.stderr)

    nbr = maxr // args.block + 1
    nbc = maxc // args.block + 1
    nreg = nbr * nbc
    print(f"[grid] regions={nreg} ({nbr}x{nbc})  windows={nwin}", file=sys.stderr)

    # accumulators [win, region]
    shape = (nwin, nreg)
    cnt_tot = np.zeros(shape, dtype=np.int64)
    cnt_move = np.zeros(shape, dtype=np.int64)
    cnt_rot = np.zeros(shape, dtype=np.int64)
    cnt_blk = np.zeros(shape, dtype=np.int64)
    cnt_idle = np.zeros(shape, dtype=np.int64)
    cnt_forced = np.zeros(shape, dtype=np.int64)
    # presence (unique agent-window-region) and flows
    inflow = np.zeros(shape, dtype=np.int64)
    presence = np.zeros(shape, dtype=np.int64)  # agent-ticks already = cnt_tot

    stride = max(1, args.tick_stride)
    for (rr, cc, kk) in recon:
        reg = (rr // args.block) * nbc + (cc // args.block)
        win = np.minimum(np.arange(makespan) // args.win, nwin - 1)
        if stride > 1:
            sel = np.arange(0, makespan, stride)
            reg_s, win_s, kk_s = reg[sel], win[sel], kk[sel]
        else:
            reg_s, win_s, kk_s = reg, win, kk
        flat = win_s * nreg + reg_s
        np.add.at(cnt_tot.reshape(-1), flat, 1)
        np.add.at(cnt_move.reshape(-1), flat, (kk_s == MOVE))
        np.add.at(cnt_rot.reshape(-1), flat, (kk_s == ROTATE))
        np.add.at(cnt_blk.reshape(-1), flat, (kk_s == BLOCKED))
        np.add.at(cnt_idle.reshape(-1), flat, (kk_s == IDLE))
        np.add.at(cnt_forced.reshape(-1), flat, (kk_s == FORCED))
        # inflow: region changes within the agent's per-window region at window granularity
        # count distinct (win,region) the agent touches => proxy for spatial churn
        # cheap inflow: number of region transitions per window
        trans = np.where(reg[1:] != reg[:-1])[0]
        if trans.size:
            wtrans = np.minimum(trans // args.win, nwin - 1)
            rtrans = reg[trans + 1]
            np.add.at(inflow.reshape(-1), wtrans * nreg + rtrans, 1)

    tot = np.maximum(cnt_tot, 1)
    move_frac = cnt_move / tot
    rot_frac = cnt_rot / tot
    blk_frac = cnt_blk / tot
    idle_frac = cnt_idle / tot
    forced_frac = cnt_forced / tot
    density = cnt_tot / (args.win / stride)  # mean agents present in region during window

    # neighbour aggregate (3x3) of current congestion + density via reshape
    def grid2d(a):
        return a.reshape(nwin, nbr, nbc)

    def neigh_mean(a2d):
        # 3x3 mean with edge padding
        p = np.pad(a2d, ((0, 0), (1, 1), (1, 1)), mode="edge")
        s = np.zeros_like(a2d, dtype=np.float64)
        for di in (0, 1, 2):
            for dj in (0, 1, 2):
                s += p[:, di:di + nbr, dj:dj + nbc]
        return s / 9.0

    blk2d = grid2d(blk_frac)
    den2d = grid2d(density)
    nb_blk = neigh_mean(blk2d).reshape(nwin, nreg)
    nb_den = neigh_mean(den2d).reshape(nwin, nreg)

    # Build supervised rows: only (w,r) cells that actually have agents, and
    # where w+H exists. Features at w, label = blk_frac at w+H (same region).
    H = args.horizon
    feat_names = ["density", "move_frac", "rot_frac", "blk_frac", "idle_frac",
                  "forced_frac", "inflow", "nb_blk", "nb_den", "win_frac"]
    X, y, y_naive, ids = [], [], [], []
    inflow_f = inflow / (args.win / stride)
    for w in range(nwin - H):
        for r in range(nreg):
            if cnt_tot[w, r] < 5:  # ignore near-empty cells (noise)
                continue
            if cnt_tot[w + H, r] < 1:
                label = 0.0
            else:
                label = blk_frac[w + H, r]
            X.append([density[w, r], move_frac[w, r], rot_frac[w, r],
                      blk_frac[w, r], idle_frac[w, r], forced_frac[w, r],
                      inflow_f[w, r], nb_blk[w, r], nb_den[w, r], w / nwin])
            y.append(label)
            y_naive.append(blk_frac[w, r])  # persistence baseline
            ids.append((w, r))

    X = np.asarray(X, dtype=np.float32)
    y = np.asarray(y, dtype=np.float32)
    y_naive = np.asarray(y_naive, dtype=np.float32)
    ids = np.asarray(ids, dtype=np.int32)
    print(f"[rows] {len(y)} supervised (win,region) examples", file=sys.stderr)
    save = dict(X=X, y=y, y_naive=y_naive, ids=ids,
                feat_names=np.array(feat_names),
                meta=np.array([team, makespan, nreg, nwin, args.win,
                               args.block, H], dtype=np.int64))
    if args.dump_grid:
        # full per-(win,region) grids so any horizon can be formed offline
        save.update(g_density=density.astype(np.float32),
                    g_move=move_frac.astype(np.float32),
                    g_rot=rot_frac.astype(np.float32),
                    g_blk=blk_frac.astype(np.float32),
                    g_idle=idle_frac.astype(np.float32),
                    g_forced=forced_frac.astype(np.float32),
                    g_inflow=inflow_f.astype(np.float32),
                    g_nbblk=nb_blk.astype(np.float32),
                    g_nbden=nb_den.astype(np.float32),
                    g_cnt=cnt_tot.astype(np.int32))
    np.savez_compressed(args.out, **save)
    print(f"[saved] {args.out}", file=sys.stderr)


if __name__ == "__main__":
    main()
