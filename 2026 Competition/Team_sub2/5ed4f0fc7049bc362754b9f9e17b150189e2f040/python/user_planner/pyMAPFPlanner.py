"""
pyMAPFPlanner.py — LoRR 2026 path planner (all-Python stack).

Design (dual-timescale 2026 model):

  * Called once per episode in a worker thread, starting from the executor's
    predicted post-window states (env.curr_states).  Emits a window of
    actions per agent; the executor (strict TPG/MCP) owns safe timing, so
    plans only need to express INTENT — flows of cells — and may contain
    step-level conflicts; the TPG staggers the real passing temporally.

  * Core: windowed causal PIBT over cells.  Each step every agent picks a
    target cell (any neighbour or stay), pushing lower-priority occupants in
    any direction.  A misaligned choice becomes a rotation this step and
    persists as a pending target until the FW is emitted.  A moveCheck pass
    downgrades FWs whose target's occupant is not itself moving out, keeping
    the internal rollout consistent.

  * Guidance: per-goal distance fields, lazily computed in numba and cached
    (LRU rows of one matrix).  Optional directional lane bias (weighted
    Dijkstra over a Dial queue) splits opposing flows onto different
    corridors, trading a little path length against head-on contention.

  * Plans chain through all remaining errands of the assigned task (errands
    complete by drive-through), so no dwell time is wasted at errands.

  * This module is the shared hub: pyTaskScheduler imports it and reuses the
    map graph, BFS kernels, distance cache and the episode time budget.

All hot loops are numba-jitted (nogil + cache) so the per-tick Python
executor is not starved of the GIL while this thread computes.  Pure-Python
fallbacks keep small maps working when numba is unavailable.
"""

import os
import sys
import time

import numpy as np
import MAPF

try:
    from numba import njit

    NUMBA = True
except Exception:  # pragma: no cover
    NUMBA = False

    def njit(*args, **kwargs):
        def wrap(f):
            return f

        if args and callable(args[0]):
            return args[0]
        return wrap


# Action encoding (matches common.h): FW=0 CR=1 CCR=2 W=3 NA=4
FW, CR, CCR, W = 0, 1, 2, 3
UNREACH = 65535
GPW = 32  # guide-path window cells per episode (>= max plan steps + slack)

DEBUG = os.environ.get("LORR_PLAN_DEBUG", "") != ""


# ---------------------------------------------------------------------------
# numba kernels
# ---------------------------------------------------------------------------


@njit(cache=True, nogil=True)
def _bfs_field(nbr, src, field, queue):
    """Fill `field` (uint16, preset to UNREACH) with BFS distances from src."""
    field[src] = 0
    queue[0] = src
    head = 0
    tail = 1
    while head < tail:
        v = queue[head]
        head += 1
        dv = field[v] + np.uint16(1)
        for k in range(4):
            u = nbr[v, k]
            if u >= 0 and field[u] == 65535:
                field[u] = dv
                queue[tail] = u
                tail += 1


@njit(cache=True, nogil=True)
def _dial_field(nbr, wcost, src, field, bucket, bhead, btail):
    """Weighted SSSP from src over reversed edges (small integer costs) via
    a Dial (bucket) queue.  field preset to UNREACH.  wcost[u, k] is the
    cost of moving from u in direction k; relaxing node v updates each u
    with nbr[u, k] == v, i.e. k = opposite of the direction from v to u.
    """
    nb = bucket.shape[0]
    field[src] = 0
    bucket[0, 0] = src
    btail[0] = 1
    remaining = 1
    dcur = 0
    while remaining > 0:
        b = dcur % nb
        while bhead[b] < btail[b]:
            v = bucket[b, bhead[b]]
            bhead[b] += 1
            remaining -= 1
            dv = field[v]
            if dv != dcur:
                continue  # stale entry
            for k in range(4):
                u = nbr[v, k]
                if u < 0:
                    continue
                kk = (k + 2) & 3  # direction from u to v
                nd = dv + wcost[u, kk]
                if nd < field[u]:
                    field[u] = nd
                    bb = nd % nb
                    if btail[bb] >= bucket.shape[1]:
                        continue  # overflow guard (should not happen)
                    bucket[bb, btail[bb]] = u
                    btail[bb] += 1
                    remaining += 1
        bhead[b] = 0
        btail[b] = 0
        dcur += 1


@njit(cache=True, nogil=True)
def _patch_bfs(nbr, goal, r0, c0, side, cols, patch, queue):
    """Bounded BFS from `goal` over the free graph, restricted to the
    side x side box anchored at (r0, c0), writing local distances into
    `patch` (preset to UNREACH by the caller)."""
    patch[(goal // cols - r0) * side + (goal % cols - c0)] = 0
    queue[0] = goal
    head = 0
    tail = 1
    while head < tail:
        v = queue[head]
        head += 1
        dv = patch[(v // cols - r0) * side + (v % cols - c0)] + np.uint16(1)
        for k in range(4):
            u = nbr[v, k]
            if u < 0:
                continue
            lr = u // cols - r0
            lc = u % cols - c0
            if lr < 0 or lr >= side or lc < 0 or lc >= side:
                continue
            li = lr * side + lc
            if patch[li] == 65535:
                patch[li] = dv
                queue[tail] = u
                tail += 1


@njit(cache=True, nogil=True)
def _astar_path(
    nbr, wcost, cols, start, goal, gsc, came, seen, stamp, hkey, hnode,
    out_path, max_expand, hw,
):
    """(Weighted) A* start -> goal over the lane-cost graph.  Edge costs
    are >= 2 per cell, so h = hw * Manhattan: hw=2 is admissible (exact
    paths), hw=3 is w=1.5 (faster, up to 50% longer paths).

    gsc/came/seen are int32[V] scratch reused across calls: seen[v] == stamp
    marks v open, == -stamp closed (no clearing between calls).  hkey/hnode
    form a binary heap of (f, node).  Writes the path goal -> start into
    out_path and returns its cell count, or -1 (no path within max_expand
    expansions, heap/path overflow)."""
    if start == goal:
        out_path[0] = goal
        return 1
    gr = goal // cols
    gc = goal % cols
    cap = hkey.shape[0]
    gsc[start] = 0
    came[start] = -1
    seen[start] = stamp
    hkey[0] = hw * (abs(start // cols - gr) + abs(start % cols - gc))
    hnode[0] = start
    hs = 1
    expanded = 0
    found = False
    while hs > 0:
        v = hnode[0]
        hs -= 1
        hkey[0] = hkey[hs]
        hnode[0] = hnode[hs]
        p = 0
        while True:
            l = 2 * p + 1
            if l >= hs:
                break
            m = l
            r = l + 1
            if r < hs and hkey[r] < hkey[l]:
                m = r
            if hkey[m] < hkey[p]:
                tk = hkey[p]
                hkey[p] = hkey[m]
                hkey[m] = tk
                tn = hnode[p]
                hnode[p] = hnode[m]
                hnode[m] = tn
                p = m
            else:
                break
        if seen[v] == -stamp:
            continue  # stale heap entry
        if v == goal:
            found = True
            break
        seen[v] = -stamp
        expanded += 1
        if expanded > max_expand:
            return -1
        gv = gsc[v]
        for k in range(4):
            u = nbr[v, k]
            if u < 0 or seen[u] == -stamp:
                continue
            ng = gv + wcost[v, k]
            if seen[u] == stamp and ng >= gsc[u]:
                continue
            gsc[u] = ng
            came[u] = v
            seen[u] = stamp
            if hs >= cap:
                return -1
            f = ng + hw * (abs(u // cols - gr) + abs(u % cols - gc))
            p = hs
            hkey[p] = f
            hnode[p] = u
            hs += 1
            while p > 0:
                par = (p - 1) >> 1
                if hkey[par] > hkey[p]:
                    tk = hkey[par]
                    hkey[par] = hkey[p]
                    hkey[p] = tk
                    tn = hnode[par]
                    hnode[par] = hnode[p]
                    hnode[p] = tn
                    p = par
                else:
                    break
    if not found:
        return -1
    L = 0
    maxlen = out_path.shape[0]
    v = goal
    while v != -1:
        if L >= maxlen:
            return -1
        out_path[L] = v
        L += 1
        v = came[v]
    return L


@njit(cache=True, nogil=True)
def _bfs_k_marks(
    nbr, start, mark, seen, stamp, queue, qdist, out_cell, out_dist, max_nodes
):
    """BFS from `start`, collecting up to K cells with mark[cell] > 0
    (K = len(out_cell)), visiting at most max_nodes cells.  Returns the
    number collected."""
    K = out_cell.shape[0]
    found = 0
    if mark[start] > 0:
        out_cell[found] = start
        out_dist[found] = 0
        found += 1
        if found >= K:
            return found
    seen[start] = stamp
    queue[0] = start
    qdist[0] = 0
    head = 0
    tail = 1
    while head < tail:
        if tail >= max_nodes:
            break
        v = queue[head]
        d = qdist[head]
        head += 1
        for k in range(4):
            u = nbr[v, k]
            if u >= 0 and seen[u] != stamp:
                seen[u] = stamp
                if mark[u] > 0:
                    out_cell[found] = u
                    out_dist[found] = d + 1
                    found += 1
                    if found >= K:
                        return found
                queue[tail] = u
                qdist[tail] = d + 1
                tail += 1
    return found


@njit(cache=True, nogil=True)
def _bfs_nearest_mark(nbr, start, mark, seen, stamp, queue, qdist):
    """BFS from `start` to the first cell with mark[cell] > 0.

    `seen` is int32 scratch stamped with `stamp` (no clearing).  Returns
    (cell, dist) or (-1, -1).
    """
    if mark[start] > 0:
        return start, 0
    seen[start] = stamp
    queue[0] = start
    qdist[0] = 0
    head = 0
    tail = 1
    while head < tail:
        v = queue[head]
        d = qdist[head]
        head += 1
        for k in range(4):
            u = nbr[v, k]
            if u >= 0 and seen[u] != stamp:
                if mark[u] > 0:
                    return u, d + 1
                seen[u] = stamp
                queue[tail] = u
                qdist[tail] = d + 1
                tail += 1
    return -1, -1


@njit(cache=True, nogil=True)
def _pibt_step(
    order,
    locs,
    oris,
    frow,
    fields,
    patch_mat,
    prow,
    pr0,
    pc0,
    pside,
    gp_win,
    gp_len,
    gp_pos,
    cols,
    nbr,
    pending,
    prev_target,
    usage,
    occ_agent,
    occ_stamp,
    dec_agent,
    dec_stamp,
    token,
    rng_seed,
    crowd_w,
    push_pen,
    frame_cand,
    frame_ncand,
    out_act,
):
    """One causal-PIBT step over cells (free-direction pushing).

    order:     agent ids, highest priority first
    locs/oris: int32[n] state at this step (locs updated by the rollout)
    frow:      int32[n] row into `fields` for the agent's goal, -1 if idle
    patch_mat/prow/pr0/pc0/pside: exact local goal patches (XL maps): when
               an agent stands inside its goal patch, candidates are scored
               by the patch (outside-patch cells become last resort), which
               commits the final approach to exact distances; far agents
               use the block-shared field in `fields`.
    gp_win/gp_len/gp_pos: per-agent guide-path windows (true-distance A*
               paths).  When gp_len[a] > 0 and no exact patch applies, the
               agent scores candidates by path progress: forward-on-path <
               stay < backward < off-path.  The off-path penalty is mild on
               purpose — hard pricing kills pushability (see the rotation
               lesson below).  gp_pos advances with the rollout; leaving
               the path zeroes gp_len (field fallback, replan next episode).
    pending:   int32[n] committed target cell awaiting rotation(s), -1 none
    prev_target: int32[n] last step's chosen cell.  Re-choosing it gets a
               key bonus below one distance unit but above the turn/jitter
               tie-breaks: agents that lose a claim transiently re-commit
               to the same heading instead of rotating to a fresh tie pick
               (heading churn measured ~2x the default's rotations/task on
               room).  Never overrides distance, so pushability is intact.
    occ_agent/occ_stamp: stamped occupancy at step start (occ read as
               occ_agent[v] when occ_stamp[v] == token)
    dec_agent/dec_stamp: stamped claim table for this step
    out_act:   int32[n] chosen action (FW/CR/CCR/W)

    Plan-level conflicts are tolerated (the executor's TPG staggers real
    passing); pushing works in any direction.  A moveCheck pass then
    downgrades FWs whose target's occupant stays, and the caller applies
    the rollout (locs/oris updates) from out_act.
    """
    n = order.shape[0]
    target = np.full(n, -1, dtype=np.int32)
    stack_agent = np.empty(96, dtype=np.int32)
    stack_ci = np.empty(96, dtype=np.int32)
    cand = np.empty(5, dtype=np.int32)
    ckey = np.empty(5, dtype=np.int64)
    root_block = np.int32(-1)

    # occupancy for this step
    for x in range(n):
        i = order[x]
        v = locs[i]
        occ_agent[v] = i
        occ_stamp[v] = token

    # honour pending rotation targets first (in priority order)
    for x in range(n):
        i = order[x]
        p = pending[i]
        if p < 0:
            continue
        if dec_stamp[p] == token and dec_agent[p] != i:
            pending[i] = -1  # lost the claim; re-decide below
            continue
        dec_agent[p] = i
        dec_stamp[p] = token
        target[i] = p

    for x in range(n):
        root = order[x]
        if target[root] >= 0:
            continue
        # iterative causal-PIBT chain from `root`
        root_block = locs[root]
        depth = 0
        stack_agent[0] = root
        stack_ci[0] = 0
        failed_child = False
        while depth >= 0:
            a = stack_agent[depth]
            loc = locs[a]
            ori = oris[a]
            fr = frow[a]

            if failed_child:
                # child could not vacate: undo our claim and try next cand
                u = target[a]
                if u >= 0:
                    target[a] = -1
                    # leave dec stamped; correct it when we re-claim
                failed_child = False

            # (re)build candidate list once per frame entry
            if stack_ci[depth] == 0:
                # exact-patch mode: agent stands inside its goal patch
                use_patch = False
                pw = prow[a]
                if pw >= 0:
                    lr = loc // cols - pr0[a]
                    lc = loc % cols - pc0[a]
                    if 0 <= lr < pside and 0 <= lc < pside:
                        if patch_mat[pw, lr * pside + lc] < 65535:
                            use_patch = True
                gl = gp_len[a]
                gpp = gp_pos[a]
                use_gp = (not use_patch) and gl > 0 and gpp < gl
                ncand = 0
                fwd = nbr[loc, ori]
                for k in range(4):
                    u = nbr[loc, k]
                    if u < 0:
                        continue
                    if use_patch:
                        lr = u // cols - pr0[a]
                        lc = u % cols - pc0[a]
                        dv = np.int64(4000)
                        if 0 <= lr < pside and 0 <= lc < pside:
                            pv = np.int64(patch_mat[pw, lr * pside + lc])
                            if pv < 65535:
                                dv = pv * 2
                    elif use_gp:
                        if gpp + 1 < gl and u == gp_win[a, gpp + 1]:
                            dv = np.int64(6)  # advance along the path
                        elif gpp > 0 and u == gp_win[a, gpp - 1]:
                            dv = np.int64(10)  # step back along the path
                        else:
                            dv = np.int64(11)  # off-path (mild penalty)
                    elif fr >= 0:
                        dv = np.int64(fields[fr, u])
                        if dv >= 65535:
                            continue
                    else:
                        dv = 12
                    key = dv * 64
                    if u != fwd:
                        key += 8  # prefer keeping heading on ties; stronger
                        # rotation pricing kills pushability (measured -50%)
                    if crowd_w > 0 and (fr < 0 or dv > 2):
                        crowd = 0
                        for k2 in range(4):
                            w = nbr[u, k2]
                            if w >= 0 and occ_stamp[w] == token and occ_agent[w] != a:
                                crowd += 1
                        if occ_stamp[u] == token and occ_agent[u] != a:
                            crowd += 2
                        key += crowd * crowd_w
                    key += (np.int64(a) * 2654435761 + np.int64(u) * 40503 + rng_seed) % 7
                    if u == prev_target[a]:
                        key -= 12  # heading consistency (see docstring)
                    if push_pen > 0 and occ_stamp[u] == token:
                        j = occ_agent[u]
                        if j != a and frow[j] >= 0 and target[j] < 0:
                            key += push_pen  # avoid displacing busy agents
                    cand[ncand] = u
                    ckey[ncand] = key
                    ncand += 1
                # stay candidate
                if use_patch:
                    lr = loc // cols - pr0[a]
                    lc = loc % cols - pc0[a]
                    pv = np.int64(patch_mat[pw, lr * pside + lc])
                    dv = pv * 2 if pv < 65535 else np.int64(1000)
                elif use_gp:
                    dv = np.int64(8) if loc == gp_win[a, gpp] else np.int64(11)
                elif fr >= 0:
                    dv = np.int64(fields[fr, loc])
                    if dv >= 65535:
                        dv = 1000
                else:
                    dv = 11  # idle prefers to stay unless pushed
                cand[ncand] = loc
                ckey[ncand] = dv * 64 + 4
                ncand += 1
                for xx in range(1, ncand):
                    kx = ckey[xx]
                    cx = cand[xx]
                    yy = xx - 1
                    while yy >= 0 and ckey[yy] > kx:
                        ckey[yy + 1] = ckey[yy]
                        cand[yy + 1] = cand[yy]
                        yy -= 1
                    ckey[yy + 1] = kx
                    cand[yy + 1] = cx
                for xx in range(ncand):
                    frame_cand[depth, xx] = cand[xx]
                frame_ncand[depth] = ncand

            advanced = False
            ci = stack_ci[depth]
            while ci < frame_ncand[depth]:
                u = frame_cand[depth, ci]
                ci += 1
                # swap prevention: cannot take the parent's origin
                if depth > 0 and u == locs[stack_agent[depth - 1]]:
                    continue
                # cycle prevention: chain cannot re-enter root origin
                if u == root_block and u != loc:
                    continue
                if dec_stamp[u] == token and dec_agent[u] != a:
                    continue
                # claim u
                dec_agent[u] = a
                dec_stamp[u] = token
                target[a] = u
                stack_ci[depth] = ci
                if u == loc:
                    # staying: success, unwind
                    depth -= 1
                    advanced = True
                    break
                j = -1
                if occ_stamp[u] == token:
                    j = occ_agent[u]
                if j >= 0 and j != a and target[j] < 0:
                    # push occupant: descend
                    if depth + 1 < 96:
                        depth += 1
                        stack_agent[depth] = j
                        stack_ci[depth] = 0
                        advanced = True
                        break
                    # depth cap: treat as success (executor sequences)
                depth -= 1
                advanced = True
                break
            if advanced:
                continue
            # all candidates failed: stay in place, report failure upward
            target[a] = loc
            dec_agent[loc] = a
            dec_stamp[loc] = token
            depth -= 1
            failed_child = True

    # ---- convert targets to actions + moveCheck ---------------------------
    for i in range(n):
        t = target[i]
        loc = locs[i]
        if t < 0 or t == loc:
            out_act[i] = W
            pending[i] = -1
            continue
        # direction of t from loc
        k = -1
        for kk in range(4):
            if nbr[loc, kk] == t:
                k = kk
                break
        if k < 0:
            out_act[i] = W
            pending[i] = -1
            continue
        if k == oris[i]:
            out_act[i] = FW
            pending[i] = -1
        else:
            rot = (k - oris[i]) % 4
            out_act[i] = CCR if rot == 3 else CR
            pending[i] = t

    # moveCheck: FW into a cell whose step-start occupant is not FWing out
    # gets downgraded to W (keeps the rollout occupancy consistent)
    for x in range(n):
        i = order[x]
        if out_act[i] != FW:
            continue
        a = i
        hops = 0
        while hops < 96:
            t = target[a]
            j = -1
            if occ_stamp[t] == token:
                j = occ_agent[t]
            if j < 0 or j == a:
                break  # free at step start: fine
            if out_act[j] == FW:
                a = j
                hops += 1
                continue
            out_act[i] = W
            pending[i] = target[i]  # keep the commitment for next step
            break

    # rollout: apply actions (recording directed-edge usage for the
    # congestion-adaptive guidance)
    for i in range(n):
        act = out_act[i]
        if act == FW:
            loc = locs[i]
            t = target[i]
            for k in range(4):
                if nbr[loc, k] == t:
                    usage[loc, k] += 1
                    break
            locs[i] = t
        elif act == CR:
            oris[i] = (oris[i] + 1) & 3
        elif act == CCR:
            oris[i] = (oris[i] - 1) & 3

    for i in range(n):
        if target[i] >= 0:
            prev_target[i] = target[i]

    # guide-path progress tracking
    for i in range(n):
        if gp_len[i] > 0 and out_act[i] == FW:
            p = gp_pos[i]
            if p + 1 < gp_len[i] and locs[i] == gp_win[i, p + 1]:
                gp_pos[i] = p + 1
            elif locs[i] != gp_win[i, p]:
                gp_len[i] = 0  # pushed off the path: field fallback


@njit(cache=True, nogil=True)
def _trace_flows(nbr, frow, fields, locs, goals, usage, max_steps):
    """Accumulate ANTICIPATED directed-edge flow: each guided agent's
    greedy field-descent route to its goal contributes one unit along
    every edge it would cross.  Unlike executed usage (~5 cells per
    agent per episode, which quantised the congestion penalty to zero
    off-warehouse), planned routes give a dense signal everywhere."""
    n = locs.shape[0]
    for i in range(n):
        fr = frow[i]
        g = goals[i]
        if fr < 0 or g < 0:
            continue
        v = locs[i]
        for _ in range(max_steps):
            if v == g:
                break
            bestd = fields[fr, v]
            best = -1
            bk = -1
            for k in range(4):
                u = nbr[v, k]
                if u >= 0:
                    du = fields[fr, u]
                    if du < bestd:
                        bestd = du
                        best = u
                        bk = k
            if best < 0:
                break  # plateau (block rep reached / unreachable)
            usage[v, bk] += 1
            v = best


# ---------------------------------------------------------------------------
# shared core (imported by pyTaskScheduler as well)
# ---------------------------------------------------------------------------


class Core:
    """Map graph + distance oracle + episode budget, shared across modules."""

    def __init__(self):
        self.ready = False
        self.episode_t0 = 0.0
        self.episode_budget_s = 1.0
        # planner's latest plan as plain int lists; the executor (same
        # interpreter) reads this instead of converting pybind enums
        self.last_plans = None
        self.last_plans_seq = 0

    def build(self, env):
        if self.ready:
            return
        rows, cols = env.rows, env.cols
        self.rows, self.cols = rows, cols
        V = rows * cols
        self.V = V

        grid = np.asarray(env.map, dtype=np.int32).reshape(rows, cols)
        free2 = grid == 0
        self.free_count = int(free2.sum())

        nbr2 = np.full((rows, cols, 4), -1, dtype=np.int32)
        cell = np.arange(V, dtype=np.int32).reshape(rows, cols)
        # 0=E, 1=S, 2=W, 3=N (matches orientation encoding)
        ok = free2[:, :-1] & free2[:, 1:]
        nbr2[:, :-1, 0] = np.where(ok, cell[:, 1:], -1)
        nbr2[:, 1:, 2] = np.where(ok, cell[:, :-1], -1)
        ok = free2[:-1, :] & free2[1:, :]
        nbr2[:-1, :, 1] = np.where(ok, cell[1:, :], -1)
        nbr2[1:, :, 3] = np.where(ok, cell[:-1, :], -1)
        self.nbr = np.ascontiguousarray(nbr2.reshape(V, 4))
        self.free_cells = np.flatnonzero(free2.ravel()).astype(np.int32)

        # directional lane bias (see module docstring)
        self.lanes = os.environ.get("LORR_LANES", "1") != "0"
        # corridor-dominated maps (1-wide aisles) bear a stronger bias:
        # wh 1576 -> 1638 with pen 3, while maze/room prefer 2
        wall_n = np.ones((rows, cols), dtype=bool)
        wall_n[1:] = ~free2[:-1]
        wall_s = np.ones((rows, cols), dtype=bool)
        wall_s[:-1] = ~free2[1:]
        wall_w = np.ones((rows, cols), dtype=bool)
        wall_w[:, 1:] = ~free2[:, :-1]
        wall_e = np.ones((rows, cols), dtype=bool)
        wall_e[:, :-1] = ~free2[:, 1:]
        corr = (free2 & wall_n & wall_s & ~(wall_e & wall_w)) | (
            free2 & wall_e & wall_w & ~(wall_n & wall_s)
        )
        corridor_frac = corr.sum() / max(1, free2.sum())
        self.corridor_frac = float(corridor_frac)
        pen_default = "3" if corridor_frac > 0.3 else "2"
        pen = int(os.environ.get("LORR_LANE_PEN", pen_default))
        wcost = np.full((V, 4), 2, dtype=np.uint8)
        if self.lanes:
            if os.environ.get("LORR_LANEMODE", "aisle") == "aisle":
                # parity of the TRAFFIC-ROW rank, not the raw row index: on
                # corridor maps whose aisles all share raw parity (the
                # warehouse: every aisle row is odd) raw parity prefers the
                # SAME direction in every aisle, leaving opposing traffic
                # no sanctioned route.  Rank majority-free rows (the real
                # traffic arteries) and alternate their parity; other rows
                # keep raw parity.  Rank is per-row, so one aisle is always
                # coherent (a per-cell cumulative count is not: irregular
                # map edges shift the ordinal between columns of the same
                # aisle, mixing directions inside one corridor — measured
                # worse, wh 1139 vs 1281).
                r = np.arange(rows, dtype=np.int32)
                c = np.arange(cols, dtype=np.int32)
                lane_r = free2.sum(axis=1) > (cols >> 1)
                rank_r = np.cumsum(lane_r) - lane_r
                oddr = np.where(lane_r, rank_r & 1, r & 1).astype(bool)
                lane_c = free2.sum(axis=0) > (rows >> 1)
                rank_c = np.cumsum(lane_c) - lane_c
                oddc = np.where(lane_c, rank_c & 1, c & 1).astype(bool)
                odd_row = np.broadcast_to(
                    oddr.reshape(rows, 1), (rows, cols)
                ).ravel()
                odd_col = np.broadcast_to(
                    oddc.reshape(1, cols), (rows, cols)
                ).ravel()
            else:
                r = np.arange(rows, dtype=np.int32).reshape(rows, 1)
                c = np.arange(cols, dtype=np.int32).reshape(1, cols)
                odd_row = np.broadcast_to((r & 1) == 1, (rows, cols)).ravel()
                odd_col = np.broadcast_to((c & 1) == 1, (rows, cols)).ravel()
            w2 = wcost.reshape(V, 4)
            w2[odd_row, 0] += pen  # east dispreferred on odd rows
            w2[~odd_row, 2] += pen  # west dispreferred on even rows
            w2[odd_col, 1] += pen  # south dispreferred on odd cols
            w2[~odd_col, 3] += pen  # north dispreferred on even cols
        self.wcost = wcost
        self.wcost_base = wcost.copy()  # congestion penalties add on top
        self.gen = 0  # bumped when wcost changes: cached fields go stale
        self._flow_ridx = None  # reverse-edge index, built on first update
        self._flow_mask = None
        self._dial_bucket = np.empty((8, V), dtype=np.int32)
        self._dial_head = np.zeros(8, dtype=np.int32)
        self._dial_tail = np.zeros(8, dtype=np.int32)

        # XL mode: far guidance via block-shared fields + exact local goal
        # patches for the final approach (per-goal fields cannot fit)
        self.xl = V > 400_000
        if self.xl:
            self.block = 64 if V > 2_000_000 else 32
            B = self.block
            self.brows = (rows + B - 1) // B
            self.bcols = (cols + B - 1) // B
            self.block_rep = np.full(self.brows * self.bcols, -1, dtype=np.int64)
            fr2 = free2
            for br in range(self.brows):
                for bc in range(self.bcols):
                    r1, r2_ = br * B, min((br + 1) * B, rows)
                    c1, c2_ = bc * B, min((bc + 1) * B, cols)
                    sub = fr2[r1:r2_, c1:c2_]
                    if not sub.any():
                        continue
                    rr, cc = np.nonzero(sub)
                    mid_r = (r2_ - r1 - 1) / 2.0
                    mid_c = (c2_ - c1 - 1) / 2.0
                    k = int(
                        np.argmin(
                            np.abs(rr - mid_r) + np.abs(cc - mid_c)
                        )
                    )
                    self.block_rep[br * self.bcols + bc] = (
                        (r1 + int(rr[k])) * cols + (c1 + int(cc[k]))
                    )
            self.patch_r = 2 * B
            self.pside = 2 * self.patch_r + 1
            pbytes = 2 * self.pside * self.pside
            pbudget = int(float(os.environ.get("LORR_PATCH_MB", "800")) * 1e6)
            self.patch_rows_max = int(max(64, min(40000, pbudget // pbytes)))
            self.patches = None  # allocated on first use (needs n)
            self.patch_of_goal = {}
            self.patch_goal_of_row = []
            self.patch_clock = None
            self.patch_free = []
            self.pclock = 0
            self.patch_frac = float(os.environ.get("LORR_PATCH_FRAC", "0.45"))
            self._patch_queue = np.empty(self.pside * self.pside, dtype=np.int32)
        else:
            self.pside = 1

        # distance-field cache: goal cell -> row of self.fields
        bytes_per_field = 2 * V
        default_mb = 1500
        if self.xl:
            need = int(np.count_nonzero(self.block_rep >= 0)) + 8
            default_mb = max(1500, (need * bytes_per_field) // 1_000_000 + 64)
        budget = int(
            float(os.environ.get("LORR_FIELD_MB", str(default_mb))) * 1e6
        )
        max_rows = int(max(64, min(8192, budget // bytes_per_field)))
        self.max_rows = max_rows
        self.fields = np.full((max_rows, V), UNREACH, dtype=np.uint16)
        self.field_of_goal = {}
        self.goal_of_row = np.full(max_rows, -1, dtype=np.int64)
        self.row_clock = np.zeros(max_rows, dtype=np.int64)
        self.row_gen = np.zeros(max_rows, dtype=np.int64)
        self.clock = 0
        self.free_rows = list(range(max_rows - 1, -1, -1))

        self._bfs_queue = np.empty(V, dtype=np.int32)
        self._bfs_qdist = np.empty(V, dtype=np.int32)
        self._seen = np.zeros(V, dtype=np.int32)
        self._stamp = 0

        # per-agent guide paths (weighted A*, see _astar_path)
        self.gp_expand = int(os.environ.get("LORR_GP_EXPAND", "150000"))
        # h weight: 2 = admissible (exact), 3 = w1.5; exact by default —
        # suboptimal guide paths measurably hurt (orz 211 vs 234)
        self.gp_hw = int(os.environ.get("LORR_GP_HW", "2"))
        self._as_g = np.empty(V, dtype=np.int32)
        self._as_came = np.empty(V, dtype=np.int32)
        self._as_seen = np.zeros(V, dtype=np.int32)
        self._as_stamp = 0
        hcap = 4 * self.gp_expand + 16
        self._as_hkey = np.empty(hcap, dtype=np.int64)
        self._as_hnode = np.empty(hcap, dtype=np.int32)
        self._as_out = np.empty(32768, dtype=np.int32)
        self.ready = True

    # -- episode budget shared between scheduler and planner ----------------
    def start_episode(self, time_limit_ms):
        self.episode_t0 = time.monotonic()
        self.episode_budget_s = time_limit_ms / 1000.0

    def deadline(self, frac):
        return self.episode_t0 + self.episode_budget_s * frac

    # -- XL helpers -----------------------------------------------------------
    def block_of(self, cell):
        return (cell // self.cols // self.block) * self.bcols + (
            cell % self.cols
        ) // self.block

    def patch_row(self, goal):
        """Row into self.patches holding the exact local field around goal
        (XL maps).  Returns (row, r0, c0), or (-1, 0, 0) when the per-episode
        budget for fresh patch computations is exhausted (the caller then
        keeps using the block field for now — harmless transient)."""
        got = self.patch_of_goal.get(goal)
        self.pclock += 1
        if got is not None:
            row = got
            self.patch_clock[row] = self.pclock
            return row, self._patch_origin[row][0], self._patch_origin[row][1]
        if time.monotonic() > self.deadline(self.patch_frac):
            return -1, 0, 0  # defer: block field guides until next episode
        if self.patches is None:
            rows_alloc = self.patch_rows_max
            self.patches = np.full(
                (rows_alloc, self.pside * self.pside), UNREACH, dtype=np.uint16
            )
            self.patch_clock = np.zeros(rows_alloc, dtype=np.int64)
            self.patch_goal_of_row = [-1] * rows_alloc
            self._patch_origin = [(0, 0)] * rows_alloc
            self.patch_free = list(range(rows_alloc - 1, -1, -1))
        if self.patch_free:
            row = self.patch_free.pop()
        else:
            row = int(np.argmin(self.patch_clock))
            old = self.patch_goal_of_row[row]
            if old >= 0:
                del self.patch_of_goal[old]
        self.patches[row, :] = UNREACH
        gr, gc = goal // self.cols, goal % self.cols
        r0 = max(0, min(gr - self.patch_r, self.rows - self.pside))
        c0 = max(0, min(gc - self.patch_r, self.cols - self.pside))
        if r0 < 0:
            r0 = 0
        if c0 < 0:
            c0 = 0
        if NUMBA:
            _patch_bfs(
                self.nbr, goal, r0, c0, self.pside, self.cols,
                self.patches[row], self._patch_queue,
            )
        else:
            self._patch_bfs_py(goal, r0, c0, self.patches[row])
        self.patch_of_goal[goal] = row
        self.patch_goal_of_row[row] = goal
        self._patch_origin[row] = (r0, c0)
        self.patch_clock[row] = self.pclock
        return row, r0, c0

    def _patch_bfs_py(self, goal, r0, c0, patch):
        from collections import deque

        side = self.pside
        cols = self.cols
        nbr = self.nbr
        patch[(goal // cols - r0) * side + (goal % cols - c0)] = 0
        q = deque([goal])
        while q:
            v = q.popleft()
            dv = patch[(v // cols - r0) * side + (v % cols - c0)] + 1
            for k in range(4):
                u = nbr[v, k]
                if u < 0:
                    continue
                lr = u // cols - r0
                lc = u % cols - c0
                if 0 <= lr < side and 0 <= lc < side:
                    li = lr * side + lc
                    if patch[li] == 65535:
                        patch[li] = dv
                        q.append(u)

    def prewarm_blocks(self, deadline):
        """Precompute all block-representative fields (XL offline phase)."""
        if not self.xl:
            return 0
        done = 0
        for rep in self.block_rep:
            if rep < 0:
                continue
            if time.monotonic() > deadline:
                break
            self.field_row(int(rep))
            done += 1
        return done

    # -- distance fields -----------------------------------------------------
    def field_row(self, goal):
        if self.xl:
            rep = int(self.block_rep[self.block_of(goal)])
            if rep >= 0:
                goal = rep
        row = self.field_of_goal.get(goal)
        self.clock += 1
        if row is not None:
            if self.row_gen[row] != self.gen and time.monotonic() <= self.deadline(0.5):
                self._fill_field(goal, row)  # wcost changed: recompute
                # (else: serve the stale field; refresh amortises over
                # episodes instead of bursting after each flow update)
            self.row_clock[row] = self.clock
            return row
        if self.free_rows:
            row = self.free_rows.pop()
        else:
            row = int(np.argmin(self.row_clock))
            old = int(self.goal_of_row[row])
            if old >= 0:
                del self.field_of_goal[old]
        self._fill_field(goal, row)
        self.field_of_goal[goal] = row
        self.goal_of_row[row] = goal
        self.row_clock[row] = self.clock
        return row

    def _fill_field(self, goal, row):
        self.fields[row, :] = UNREACH
        if NUMBA:
            if self.lanes or self.gen > 0:
                self._dial_head[:] = 0
                self._dial_tail[:] = 0
                _dial_field(
                    self.nbr, self.wcost, goal, self.fields[row],
                    self._dial_bucket, self._dial_head, self._dial_tail,
                )
            else:
                _bfs_field(self.nbr, goal, self.fields[row], self._bfs_queue)
        else:
            self._bfs_py(goal, self.fields[row])
        self.row_gen[row] = self.gen

    def _bfs_py(self, src, field):
        from collections import deque

        nbr = self.nbr
        field[src] = 0
        q = deque([src])
        while q:
            v = q.popleft()
            dv = field[v] + 1
            for k in range(4):
                u = nbr[v, k]
                if u >= 0 and field[u] == 65535:
                    field[u] = dv
                    q.append(u)

    def dist(self, from_cell, goal):
        return int(self.fields[self.field_row(goal), from_cell])

    # -- XL far guidance: agent-aware block-rep choice -------------------------
    def best_rep_row(self, loc, g, prev_rep):
        """Field row of the block rep r (goal's 3x3 block neighbourhood)
        minimising dist(loc, r) + dist(r, g) — the best rep-routed upper
        bound on dist(loc, g) for THIS agent.  Fixes the wrong-side-of-
        obstacle trap of always descending toward the goal's own rep: a
        wrong-side rep pays its full detour in the dist(r, g) term.
        Returns (row, rep); (-1, -1) if no reachable rep."""
        bg = self.block_of(g)
        br0 = bg // self.bcols
        bc0 = bg % self.bcols
        own = int(self.block_rep[bg])
        own_row = -1
        own_score = 1 << 30
        best_row = -1
        best_rep = -1
        best = 1 << 30
        prev_score = 1 << 30
        prev_row = -1
        for dr in (-1, 0, 1):
            br = br0 + dr
            if br < 0 or br >= self.brows:
                continue
            for dc in (-1, 0, 1):
                bc = bc0 + dc
                if bc < 0 or bc >= self.bcols:
                    continue
                rep = int(self.block_rep[br * self.bcols + bc])
                if rep < 0:
                    continue
                row = self.field_of_goal.get(rep)
                if row is None:
                    continue  # prewarm budget miss: skip, never SSSP here
                fl = int(self.fields[row, loc])
                fg = int(self.fields[row, g])
                if fl >= UNREACH or fg >= UNREACH:
                    continue
                score = fl + fg
                if rep == own:
                    own_score = score
                    own_row = row
                if rep == prev_rep:
                    prev_score = score
                    prev_row = row
                if score < best:
                    best = score
                    best_row = row
                    best_rep = rep
        # stick with the goal's own rep unless an alternative wins clearly
        # (only genuine wrong-side traps have detours worth rerouting for;
        # eager switching measurably hurts: orz 221 vs 234)
        if own_row >= 0 and own_score <= best + 4 * self.block:
            return own_row, own
        if prev_row >= 0 and prev_score <= best + 6:
            return prev_row, prev_rep
        return best_row, best_rep

    # -- congestion-adaptive guidance ------------------------------------------
    def flow_update(self, usage, k_episodes, alpha, cap):
        """Fold smoothed directed-edge usage into the edge costs and mark
        every cached field stale (recomputed lazily on next lookup).  The
        usage array decays by half so the estimate tracks a moving window;
        small alpha + the cap keep the equilibrium from oscillating.

        Direction k at cell v is penalised by the OPPOSING direction's
        usage on the same edge (u -> v traffic taxes v -> u), so whichever
        direction claims a corridor first keeps it and opposing traffic
        reroutes: emergent one-way streets.  Penalising an edge by its own
        usage taxes the sanctioned lane direction too and measured flat."""
        if self._flow_ridx is None:
            # reverse-edge index: for (v, k) the flat index of (u, k+2)
            V = self.V
            idx = np.empty((V, 4), dtype=np.int64)
            for k in range(4):
                u = self.nbr[:, k].astype(np.int64)
                safe = np.where(u >= 0, u, 0)
                idx[:, k] = safe * 4 + ((k + 2) & 3)
                idx[u < 0, k] = 0
            self._flow_ridx = idx.ravel()
            self._flow_mask = (self.nbr >= 0).ravel()
        opp = usage.ravel()[self._flow_ridx].astype(np.float32)
        opp[~self._flow_mask] = 0.0
        pen = opp * (alpha / max(1, k_episodes))
        np.minimum(pen, cap, out=pen)
        self.wcost = self.wcost_base + pen.astype(np.uint8).reshape(-1, 4)
        self.gen += 1
        usage >>= 1

    # -- guide paths ----------------------------------------------------------
    def astar(self, start, goal):
        """True-distance lane-cost path start -> goal as an int32 array
        (start first), or None (no numba / overflow / expansion cap)."""
        if not NUMBA:
            return None
        self._as_stamp += 1
        L = int(
            _astar_path(
                self.nbr, self.wcost, self.cols, start, goal,
                self._as_g, self._as_came, self._as_seen, self._as_stamp,
                self._as_hkey, self._as_hnode, self._as_out, self.gp_expand,
                self.gp_hw,
            )
        )
        if L <= 0:
            return None
        return self._as_out[:L][::-1].copy()

    # -- k nearest marked cells (scheduler) -----------------------------------
    def k_marks(self, start, mark, out_cell, out_dist, max_nodes=1 << 30):
        self._stamp += 1
        if NUMBA:
            return int(
                _bfs_k_marks(
                    self.nbr, start, mark, self._seen, self._stamp,
                    self._bfs_queue, self._bfs_qdist, out_cell, out_dist,
                    max_nodes,
                )
            )
        cell, d = self.nearest_mark(start, mark)
        if cell < 0:
            return 0
        out_cell[0] = cell
        out_dist[0] = d
        return 1

    # -- nearest marked cell (scheduler) --------------------------------------
    def nearest_mark(self, start, mark):
        self._stamp += 1
        if NUMBA:
            cell, d = _bfs_nearest_mark(
                self.nbr,
                start,
                mark,
                self._seen,
                self._stamp,
                self._bfs_queue,
                self._bfs_qdist,
            )
            return int(cell), int(d)
        from collections import deque

        if mark[start] > 0:
            return start, 0
        seen = {start}
        q = deque([(start, 0)])
        nbr = self.nbr
        while q:
            v, d = q.popleft()
            for k in range(4):
                u = nbr[v, k]
                if u >= 0 and u not in seen:
                    if mark[u] > 0:
                        return int(u), d + 1
                    seen.add(u)
                    q.append((u, d + 1))
        return -1, -1


CORE = Core()


# ---------------------------------------------------------------------------
# planner
# ---------------------------------------------------------------------------


class pyMAPFPlanner:
    def __init__(self):
        self.env = None

    # ------------------------------------------------------------------
    def initialize(self, preprocess_time_limit: int):
        if not NUMBA:
            # SystemExit bypasses the crash guards on purpose: without
            # numba the pure-Python fallbacks are uncompetitively slow,
            # and a visible submission failure beats a silent one
            raise SystemExit("numba failed to import; refusing to run")
        try:
            self._initialize(preprocess_time_limit)
        except Exception:
            import traceback

            traceback.print_exc(file=sys.stderr)

    def _initialize(self, preprocess_time_limit: int):
        t0 = time.monotonic()
        sys.setswitchinterval(0.0005)  # keep executor ticks responsive (GIL)
        env = self.env
        CORE.build(env)
        n = env.num_of_agents
        self.n = n
        self.prio = np.zeros(n, dtype=np.int64)
        self.pending = np.full(n, -1, dtype=np.int32)
        self.prev_target = np.full(n, -1, dtype=np.int32)
        # heading-consistency bonus A/B gate (LORR_PREVT=0 disables)
        self.prevt_on = os.environ.get("LORR_PREVT", "1") != "0"
        # congestion-adaptive guidance: periodic wcost update from planned
        # edge usage.  On XL maps the budget-amortised stale refresh in
        # field_row absorbs the cache invalidation (iron 657 -> 672, orz
        # neutral), so it is on everywhere.
        flow_env = os.environ.get("LORR_FLOW", "auto")
        self.flow_on = flow_env != "0" 
        self.flow_k = int(os.environ.get("LORR_FLOW_K", "8"))
        # planned-route traces accumulate ~100x faster than executed
        # usage did, hence the much smaller default alpha
        self.flow_alpha = float(os.environ.get("LORR_FLOW_A", "0.02"))
        self.pflow = os.environ.get("LORR_PFLOW", "1") != "0"
        self.flow_cap = int(os.environ.get("LORR_FLOW_CAP", "3"))
        self.usage = np.zeros((CORE.V, 4), dtype=np.int32)
        self._occ_agent = np.full(CORE.V, -1, dtype=np.int32)
        self._occ_stamp = np.zeros(CORE.V, dtype=np.int64)
        self._dec_agent = np.full(CORE.V, -1, dtype=np.int32)
        self._dec_stamp = np.zeros(CORE.V, dtype=np.int64)
        self._frame_cand = np.empty((96, 5), dtype=np.int32)
        self._frame_ncand = np.empty(96, dtype=np.int32)
        self._token = 0
        self.crowd_w = int(os.environ.get("LORR_CROWD_W", "0"))
        # sub-dv-unit penalty for stepping onto a busy undecided agent:
        # prefers equal-distance free cells over displacing workers
        self.push_pen = int(os.environ.get("LORR_PUSHPEN", "0"))
        self._prow = np.full(n, -1, dtype=np.int32)
        self._pr0 = np.zeros(n, dtype=np.int32)
        self._pc0 = np.zeros(n, dtype=np.int32)
        self._patch_dummy = np.full((1, 1), UNREACH, dtype=np.uint16)
        # goal-chain cache: agent -> (task_id, idx_next_loc, [remaining locs])
        self._chain_cache = [(-1, -1, None)] * n

        # guide paths: opt-in only (w=1.5 A* paths measurably underperform
        # the true-distance field lookups on XL maps: orz 211 vs 234)
        self.gp_on = NUMBA and os.environ.get("LORR_GP", "0") == "1"
        # agent-aware block-rep choice for XL far guidance (A/B gate)
        self.repsel = os.environ.get("LORR_REPSEL", "1") != "0"
        self._rep_prev = np.full(n, -1, dtype=np.int64)
        self.episode = 0
        self._gp_path = [None] * n  # full path arrays (start..goal)
        self._gp_goal = np.full(n, -1, dtype=np.int64)
        self._gp_ptr = np.zeros(n, dtype=np.int64)  # loc's index in path
        self._gp_backoff = np.zeros(n, dtype=np.int64)
        self._gp_win = np.zeros((n, GPW), dtype=np.int32)
        self._gp_len = np.zeros(n, dtype=np.int32)
        self._gp_pos = np.zeros(n, dtype=np.int32)

        if NUMBA:  # compile kernels now, not during the first episode
            CORE.start_episode(60_000)  # generous budget during warmup
            start = int(CORE.free_cells[0])
            row = CORE.field_row(start)
            CORE.nearest_mark(start, np.zeros(CORE.V, dtype=np.int32))
            if CORE.xl:
                CORE.patch_row(start)
            order = np.zeros(1, dtype=np.int32)
            locs = np.array([start], dtype=np.int32)
            oris = np.zeros(1, dtype=np.int32)
            frow = np.full(1, row, dtype=np.int32)
            pend = np.full(1, -1, dtype=np.int32)
            oa = np.zeros(1, dtype=np.int32)
            pw = np.full(1, -1, dtype=np.int32)
            pz = np.zeros(1, dtype=np.int32)
            gpw = np.zeros((1, GPW), dtype=np.int32)
            gpz = np.zeros(1, dtype=np.int32)
            _pibt_step(
                order, locs, oris, frow, CORE.fields,
                self._patch_dummy, pw, pz, pz, 1,
                gpw, gpz, gpz.copy(), CORE.cols,
                CORE.nbr, pend, pend.copy(), self.usage,
                self._occ_agent, self._occ_stamp,
                self._dec_agent, self._dec_stamp, 1, 7, 0, 0,
                self._frame_cand, self._frame_ncand, oa,
            )
            self._occ_stamp[:] = 0
            self._dec_stamp[:] = 0
            nb = CORE.nbr[start]
            other = int(nb[nb >= 0][0]) if (nb >= 0).any() else start
            CORE.astar(start, other)  # compile the A* kernel too

        # XL offline phase: precompute all block-representative fields so no
        # online episode ever pays for a full-map SSSP
        if CORE.xl:
            budget = t0 + max(1.0, preprocess_time_limit / 1000.0 * 0.85)
            done = CORE.prewarm_blocks(budget)
            if DEBUG:
                print(
                    f"[init] prewarmed {done} block fields in "
                    f"{time.monotonic()-t0:.1f}s",
                    file=sys.stderr,
                    flush=True,
                )

    # ------------------------------------------------------------------
    def _gp_maintain(self, i, loc, g, w_steps, deadline):
        """Keep agent i's guide path fresh for goal g from position loc.

        Relocates loc on the cached path (the executor may run any prefix
        of last episode's rollout, so scan backward from the cursor) and
        fills the episode window; (re)runs A* on goal change or when the
        agent was pushed off the path, inside the episode budget."""
        pa = self._gp_path[i]
        if self._gp_goal[i] == g and pa is not None:
            ptr = int(self._gp_ptr[i])
            lo = max(0, ptr - w_steps - 4)
            hi = min(len(pa), ptr + 4)
            hit = np.nonzero(pa[lo:hi] == loc)[0]
            if hit.size:
                ptr = lo + int(hit[0])
            else:
                hit = np.nonzero(pa == loc)[0]
                ptr = int(hit[0]) if hit.size else -1
            if ptr >= 0:
                self._gp_ptr[i] = ptr
                k = min(GPW, len(pa) - ptr)
                self._gp_win[i, :k] = pa[ptr : ptr + k]
                self._gp_len[i] = k
                self._gp_pos[i] = 0
                return 0
        self._gp_len[i] = 0
        if self.episode < self._gp_backoff[i]:
            return 0
        if time.monotonic() > deadline:
            return 0
        path = CORE.astar(loc, g)
        self._gp_goal[i] = g
        if path is None:
            self._gp_path[i] = None
            self._gp_backoff[i] = self.episode + 4
            return 1
        self._gp_path[i] = path
        self._gp_ptr[i] = 0
        k = min(GPW, len(path))
        self._gp_win[i, :k] = path[:k]
        self._gp_len[i] = k
        self._gp_pos[i] = 0
        return 1

    def plan(self, time_limit: int) -> list:
        try:
            return self._plan(time_limit)
        except Exception:  # never crash the bridge: idle one episode
            import traceback

            traceback.print_exc(file=sys.stderr)
            return [[] for _ in range(self.env.num_of_agents)]

    def _plan(self, time_limit: int) -> list:
        env = self.env
        n = env.num_of_agents
        if CORE.episode_t0 <= 0 or time.monotonic() - CORE.episode_t0 > 60:
            CORE.start_episode(time_limit)
        deadline = CORE.deadline(0.80)

        d = max(1, env.max_counter)
        episode_ticks = max(
            1, env.min_planner_communication_time // max(1, env.action_time)
        )
        # one step beyond the executor's window (same LORR_WIN_EXTRA knob):
        # the TPG rollout trims to what is executable within the window, so
        # matching supply keeps queues filled without waste
        w_steps = (
            episode_ticks // d
            + 1
            + int(os.environ.get("LORR_WIN_EXTRA", "0"))
            + 1
        )

        t_setup0 = time.monotonic() if DEBUG else 0.0
        # ---- start states, goal chains -------------------------------------
        locs = np.empty(n, dtype=np.int32)
        oris = np.empty(n, dtype=np.int32)
        frow = np.full(n, -1, dtype=np.int32)
        goal_chain = [None] * n
        states = env.curr_states
        for i in range(n):
            s = states[i]
            locs[i] = s.location
            o = s.orientation
            oris[i] = o if 0 <= o <= 3 else 0

        t_states = time.monotonic() - t_setup0 if DEBUG else 0.0
        task_pool = env.task_pool
        schedule = np.asarray(env.curr_task_schedule)
        xl = CORE.xl
        prow = self._prow
        pr0 = self._pr0
        pc0 = self._pc0
        prow[:] = -1
        chain_cache = self._chain_cache
        guidance_deadline = CORE.deadline(0.60)
        gp_deadline = CORE.deadline(0.55)
        self.episode += 1
        gp_on = self.gp_on
        if gp_on:
            self._gp_len[:] = 0  # windows are rebuilt fresh each episode
        n_astar = 0
        n_guided = 0
        pf0 = CORE.pclock if xl else 0
        ff0 = CORE.clock
        fc0 = len(CORE.field_of_goal)
        for i in range(n):
            chain = None
            tid = int(schedule[i])
            if tid >= 0:
                ctid, cidx, cchain = chain_cache[i]
                try:
                    task = task_pool[tid]
                    idx = task.idx_next_loc
                    if ctid == tid and cidx == idx and not os.environ.get("LORR_NOCC"):
                        chain = cchain
                    else:
                        tl = task.locations
                        chain = [tl[k] for k in range(idx, len(tl))]
                        chain_cache[i] = (tid, idx, chain)
                except KeyError:
                    chain = None
            if chain:
                if time.monotonic() > guidance_deadline:
                    continue  # out of budget: this agent idles one episode
                n_guided += 1
                goal_chain[i] = chain
                if xl and self.repsel:
                    row, rep = CORE.best_rep_row(
                        int(locs[i]), chain[0], int(self._rep_prev[i])
                    )
                    self._rep_prev[i] = rep
                    frow[i] = row if row >= 0 else CORE.field_row(chain[0])
                else:
                    frow[i] = CORE.field_row(chain[0])
                if CORE.fields[frow[i], locs[i]] == UNREACH:
                    frow[i] = -1
                    goal_chain[i] = None
                elif xl:
                    # exact patch only once the agent approaches its goal;
                    # far agents ride the block field (huge patch savings)
                    g = chain[0]
                    lc0 = int(locs[i])
                    md = abs(lc0 // CORE.cols - g // CORE.cols) + abs(
                        lc0 % CORE.cols - g % CORE.cols
                    )
                    if md <= CORE.patch_r:
                        row, r0, c0 = CORE.patch_row(g)
                        prow[i] = row
                        pr0[i] = r0
                        pc0[i] = c0
            if gp_on and goal_chain[i] is not None:
                loc0 = int(locs[i])
                skip_gp = False
                if prow[i] >= 0:
                    # exact patch already guides from here: no path needed
                    lr = loc0 // CORE.cols - int(pr0[i])
                    lc = loc0 % CORE.cols - int(pc0[i])
                    if 0 <= lr < CORE.pside and 0 <= lc < CORE.pside:
                        if CORE.patches[prow[i], lr * CORE.pside + lc] < UNREACH:
                            skip_gp = True
                if not skip_gp:
                    n_astar += self._gp_maintain(
                        i, loc0, chain[0], w_steps, gp_deadline
                    )

        t_guid = time.monotonic() - t_setup0 if DEBUG else 0.0
        # ---- priorities: longest since progress first ----------------------
        self.prio += 1
        for i in range(n):
            if goal_chain[i] is None:
                self.prio[i] = 0
        order = np.argsort(-self.prio, kind="stable").astype(np.int32)

        self.pending[:] = -1
        if not self.prevt_on:
            self.prev_target[:] = -1
        goal_arr = np.full(n, -1, dtype=np.int64)
        for i in range(n):
            ch = goal_chain[i]
            if ch is not None:
                goal_arr[i] = ch[0]
        chain_pos = np.zeros(n, dtype=np.int32)

        # ---- synchronous steps ---------------------------------------------
        plans = [[] for _ in range(n)]
        out_act = np.zeros(n, dtype=np.int32)
        act_mat = np.zeros((n, w_steps), dtype=np.int8)
        steps_done = 0
        for step in range(w_steps):
            if time.monotonic() > deadline:
                break
            self._token += 1
            _pibt_step(
                order,
                locs,
                oris,
                frow,
                CORE.fields,
                CORE.patches if (xl and CORE.patches is not None) else self._patch_dummy,
                prow,
                pr0,
                pc0,
                CORE.pside if xl else 1,
                self._gp_win,
                self._gp_len,
                self._gp_pos,
                CORE.cols,
                CORE.nbr,
                self.pending,
                self.prev_target,
                self.usage,
                self._occ_agent,
                self._occ_stamp,
                self._dec_agent,
                self._dec_stamp,
                self._token,
                self._token * 131 + 17,
                self.crowd_w,
                self.push_pen,
                self._frame_cand,
                self._frame_ncand,
                out_act,
            )
            act_mat[:, steps_done] = out_act
            steps_done += 1
            for i in range(n):
                a = int(out_act[i])
                plans[i].append(a)
                if a == FW:
                    ch = goal_chain[i]
                    if ch is not None and locs[i] == ch[chain_pos[i]]:
                        self.prio[i] = 0
                        if gp_on:
                            # path targeted the old goal: replan next episode
                            self._gp_len[i] = 0
                            self._gp_goal[i] = -1
                        if chain_pos[i] + 1 < len(ch):
                            chain_pos[i] += 1
                            nxt_goal = ch[chain_pos[i]]
                            if xl and self.repsel:
                                row, rep = CORE.best_rep_row(
                                    int(locs[i]), nxt_goal,
                                    int(self._rep_prev[i]),
                                )
                                self._rep_prev[i] = rep
                                frow[i] = (
                                    row if row >= 0
                                    else CORE.field_row(nxt_goal)
                                )
                            else:
                                frow[i] = CORE.field_row(nxt_goal)
                            prow[i] = -1
                            if xl:
                                lc0 = int(locs[i])
                                md = abs(
                                    lc0 // CORE.cols - nxt_goal // CORE.cols
                                ) + abs(lc0 % CORE.cols - nxt_goal % CORE.cols)
                                if md <= CORE.patch_r:
                                    row, r0, c0 = CORE.patch_row(nxt_goal)
                                    prow[i] = row
                                    pr0[i] = r0
                                    pc0[i] = c0
                        else:
                            frow[i] = -1
                            prow[i] = -1

        if self.flow_on and self.pflow and NUMBA:
            # locs holds the post-rollout positions here: routes from the
            # window's end are what next episodes will actually face
            _trace_flows(
                CORE.nbr, frow, CORE.fields, locs, goal_arr, self.usage, 600
            )
        if self.flow_on and self.episode % self.flow_k == 0:
            CORE.flow_update(
                self.usage, self.flow_k, self.flow_alpha, self.flow_cap
            )

        CORE.last_plans = plans
        CORE.last_plans_mat = act_mat[:, :steps_done]
        CORE.last_plans_len = np.full(n, steps_done, dtype=np.int64)
        CORE.last_plans_seq += 1

        if DEBUG:
            now = time.monotonic()
            dt = now - CORE.episode_t0
            sched_ms = (t_setup0 - CORE.episode_t0) * 1000
            steps_ms = (now - t_setup0) * 1000 - t_guid * 1000
            real = sum(sum(1 for a in p if a != W) for p in plans)
            print(
                f"[plan] dt={dt*1000:.0f}ms sched={sched_ms:.0f} "
                f"states={t_states*1000:.0f} guid={t_guid*1000:.0f} "
                f"steps={steps_ms:.0f} "
                f"nsteps={len(plans[0]) if n else 0} real={real} "
                f"guided={n_guided} astar={n_astar} "
                f"newfields={len(CORE.field_of_goal)-fc0}",
                file=sys.stderr,
                flush=True,
            )
        return plans
