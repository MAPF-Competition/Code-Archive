"""
pyExecutor.py — strict TPG/MCP executor (LoRR 2026), array/numba edition.

Semantics are identical to the pure-Python version this replaces:

  * Per-cell FIFO visitor queues (the TPG): an agent may START a forward
    move iff it heads the target cell's queue; entries pop when the
    agent's DISCRETE location departs a cell.  Order implies vacancy, so
    execution is deadlock-free and the simulator never rejects a start.

  * process_new_plan appends the new plan PLAN-TIME-MAJOR, then runs a
    no-delay MCP rollout over one communication window from the real
    states and TRIMS the staged queues to the rollout-executed prefix
    (append-then-truncate satisfies the staged-prefix rule; the rollout
    is the feasibility certificate).  Committed (started) actions are
    facts: they execute unconditionally before the gated rollout and are
    never trimmed.

  * next_command: two passes per tick — ALL arrival bookkeeping first,
    then decisions — with a fast path that GOes committed actions
    without any reads (completion is predicted by an eta countdown and
    verified by one read when due; delays simply retry).

Why the rewrite: the simulator taxes process_new_plan overruns with
forced ALL-AGENT wait ticks (Simulator.cpp: one lost tick per 100ms of
overrun) and next_command overruns likewise.  The pure-Python loops were
O(window x n) per episode and O(n) per tick — fatal at the 6,500-10,000
agent scale the evaluation actually runs (2024 archive conventions) on
the evaluation machine's slower CPU/Python.  All hot loops now run in
numba kernels over preallocated arrays; the pybind boundary is reduced
to per-episode staged extends/trims and per-tick reads for the few
agents whose action completion is due.

The TPG lives in a double-buffered pooled linked list: two (head, tail,
stamp) array sets alternate per episode, entries bump-allocate from the
matching pool half, and "repair removes" mark entries dead in place.
"""

import os
import sys
from collections import deque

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


FW, CR, CCR, W, NA = 0, 1, 2, 3, 4
IDLE, MOVING, TURNING = 0, 1, 2
GO = MAPF.ExecutionCommand.GO
STOP = MAPF.ExecutionCommand.STOP

DEBUG = os.environ.get("LORR_EXEC_DEBUG", "") != ""


# ---------------------------------------------------------------------------
# kernels
# ---------------------------------------------------------------------------


@njit(cache=True, nogil=True)
def _k_process(
    n, window, first,
    loc, ori, cnt,
    plan_mat, plan_len,
    mq, mhead, mlen,
    heads, tails, stamps, stamp_val, parity,
    ent_agent, ent_next, half,
    delta,
    out_loc, out_ori, out_keep, phase, eta, d,
):
    """Whole process_new_plan core over arrays.

    OLD structure (parity^1) gates the rollout; NEW structure (parity)
    is built as the rollout executes.  Returns the number of pool
    entries used (bump cursor) for the NEW half.
    """
    QCAP = mq.shape[1]
    oldp = 1 - parity
    ohead = heads[oldp]
    ostamp = stamps[oldp]
    nhead = heads[parity]
    ntail = tails[parity]
    nstamp = stamps[parity]
    obase = oldp * half
    nbase = parity * half

    # 0) compact mirrors to head 0
    for i in range(n):
        h = mhead[i]
        if h > 0:
            L = mlen[i]
            for t in range(h, L):
                mq[i, t - h] = mq[i, t]
            mlen[i] = L - h
            mhead[i] = 0

    # first call: seed the OLD structure with current cells (agent order)
    if first:
        cur = obase
        for i in range(n):
            c = loc[i]
            ent_agent[cur] = i
            ent_next[cur] = -1
            if ostamp[c] == stamp_val - 1:
                ent_next[tails[oldp][c]] = cur
                tails[oldp][c] = cur
            else:
                ohead[c] = cur
                tails[oldp][c] = cur
                ostamp[c] = stamp_val - 1
            cur += 1

    # 1) predicted cursors from surviving mirrors, then plan append
    #    (plan-time-major: step outer, agent inner) capped at `window`
    #    TOTAL queue length; FW targets get OLD-structure entries so the
    #    gated rollout sees the new plan's visit order.
    pl = np.empty(n, dtype=np.int64)
    po = np.empty(n, dtype=np.int64)
    for i in range(n):
        p = loc[i]
        o = ori[i]
        for t in range(mlen[i]):
            v = mq[i, t]
            if v == FW:
                p += delta[o]
            elif v == CR:
                o = (o + 1) & 3
            else:
                o = (o - 1) & 3
        pl[i] = p
        po[i] = o

    # bump cursor for OLD half continues after first-seed (or reuse of
    # last episode's entries): we cannot know last episode's cursor, so
    # plan-append entries for the OLD structure allocate from the TOP of
    # the old half downward (they never collide with the bottom-up
    # allocations of the previous episode because each half is sized for
    # both uses: n seeds + n*window appends + n*window dests <= half)
    ocur = obase + half - 1
    for t in range(window):
        for i in range(n):
            if t >= plan_len[i]:
                continue
            if mlen[i] >= QCAP:
                continue  # hard capacity guard only; the trim bounds depth
            v = plan_mat[i, t]
            if v == FW:
                tgt = pl[i] + delta[po[i]]
                ent_agent[ocur] = i
                ent_next[ocur] = -1
                if ostamp[tgt] == stamp_val - 1:
                    ent_next[tails[oldp][tgt]] = ocur
                    tails[oldp][tgt] = ocur
                else:
                    ohead[tgt] = ocur
                    tails[oldp][tgt] = ocur
                    ostamp[tgt] = stamp_val - 1
                ocur -= 1
                pl[i] = tgt
                mq[i, mlen[i]] = FW
                mlen[i] += 1
            elif v == CR:
                po[i] = (po[i] + 1) & 3
                mq[i, mlen[i]] = CR
                mlen[i] += 1
            elif v == CCR:
                po[i] = (po[i] - 1) & 3
                mq[i, mlen[i]] = CCR
                mlen[i] += 1
            # W/NA are never staged

    # 2) rollout state
    cur_loc = np.empty(n, dtype=np.int64)
    cur_ori = np.empty(n, dtype=np.int64)
    idx = np.zeros(n, dtype=np.int64)
    for i in range(n):
        cur_loc[i] = loc[i]
        cur_ori[i] = ori[i]

    # committed (started) actions are facts: execute unconditionally
    for i in range(n):
        if mlen[i] > 0 and cnt[i] > 0:
            v = mq[i, 0]
            if v == FW:
                c = cur_loc[i]
                if ostamp[c] == stamp_val - 1:
                    e = ohead[c]
                    while e >= 0 and ent_agent[e] < 0:
                        e = ent_next[e]
                    if e >= 0 and ent_agent[e] == i:
                        nx = ent_next[e]
                        while nx >= 0 and ent_agent[nx] < 0:
                            nx = ent_next[nx]
                        if nx >= 0:
                            ohead[c] = nx
                        else:
                            ostamp[c] = 0  # emptied
                cur_loc[i] = cur_loc[i] + delta[cur_ori[i]]
            elif v == CR:
                cur_ori[i] = (cur_ori[i] + 1) & 3
            else:
                cur_ori[i] = (cur_ori[i] - 1) & 3
            idx[i] = 1

    # seed NEW structure with rollout-start cells (agent order)
    ncur = nbase
    for i in range(n):
        c = cur_loc[i]
        ent_agent[ncur] = i
        ent_next[ncur] = -1
        if nstamp[c] == stamp_val:
            ent_next[ntail[c]] = ncur
            ntail[c] = ncur
        else:
            nhead[c] = ncur
            ntail[c] = ncur
            nstamp[c] = stamp_val
        ncur += 1

    # gated no-delay MCP rollout; moved agents pop OLD old-cell heads and
    # append NEW dest entries (in move order), exactly like the dict
    # implementation
    moved_i = np.empty(n, dtype=np.int64)
    moved_old = np.empty(n, dtype=np.int64)
    moved_new = np.empty(n, dtype=np.int64)
    for _ in range(window):
        nm = 0
        for i in range(n):
            if idx[i] >= mlen[i]:
                continue
            v = mq[i, idx[i]]
            if v == FW:
                nxt = cur_loc[i] + delta[cur_ori[i]]
                if ostamp[nxt] == stamp_val - 1:
                    e = ohead[nxt]
                    while e >= 0 and ent_agent[e] < 0:
                        e = ent_next[e]
                    if e >= 0 and ent_agent[e] == i:
                        idx[i] += 1
                        moved_i[nm] = i
                        moved_old[nm] = cur_loc[i]
                        moved_new[nm] = nxt
                        nm += 1
                        cur_loc[i] = nxt
            elif v == CR:
                cur_ori[i] = (cur_ori[i] + 1) & 3
                idx[i] += 1
            else:
                cur_ori[i] = (cur_ori[i] - 1) & 3
                idx[i] += 1
        for m in range(nm):
            i = moved_i[m]
            c = moved_old[m]
            if ostamp[c] == stamp_val - 1:
                e = ohead[c]
                while e >= 0 and ent_agent[e] < 0:
                    e = ent_next[e]
                if e >= 0 and ent_agent[e] == i:
                    nx = ent_next[e]
                    while nx >= 0 and ent_agent[nx] < 0:
                        nx = ent_next[nx]
                    if nx >= 0:
                        ohead[c] = nx
                    else:
                        ostamp[c] = 0
            c = moved_new[m]
            ent_agent[ncur] = i
            ent_next[ncur] = -1
            if nstamp[c] == stamp_val:
                ent_next[ntail[c]] = ncur
                ntail[c] = ncur
            else:
                nhead[c] = ncur
                ntail[c] = ncur
                nstamp[c] = stamp_val
            ncur += 1

    # 3) trim to the rollout-executed prefix + phase adoption
    for i in range(n):
        mlen[i] = idx[i]
        out_keep[i] = idx[i]
        out_loc[i] = cur_loc[i]
        out_ori[i] = cur_ori[i]
        if cnt[i] > 0 and mlen[i] > 0:
            phase[i] = MOVING if mq[i, 0] == FW else TURNING
            eta[i] = d - cnt[i]
        else:
            phase[i] = IDLE
            eta[i] = 0
    return ncur - nbase


@njit(cache=True, nogil=True)
def _k_tick1(n, phase, eta, out_due):
    """Pass-1 fast path: decrement committed etas; collect agents whose
    completion is due (they need one authoritative read)."""
    nd = 0
    for i in range(n):
        ph = phase[i]
        if ph != IDLE:
            if eta[i] > 1:
                eta[i] -= 1
            else:
                out_due[nd] = i
                nd += 1
    return nd


@njit(cache=True, nogil=True)
def _k_tick2(
    n, ndue, due, obs_a, obs_cnt,
    loc, ori, phase, eta, d,
    mq, mhead, mlen,
    head, tail, stampv, stamp_val,
    ent_agent, ent_next,
    delta,
    cmds,
):
    """Completions for due agents (arrival pops BEFORE any decision),
    then decisions for every idle agent.  cmds: 0=GO 1=STOP."""
    # ---- completions ------------------------------------------------------
    for x in range(ndue):
        i = due[x]
        ph = phase[i]
        if ph == MOVING:
            nl = obs_a[x]
            if nl == loc[i]:
                eta[i] -= 1
                if eta[i] < -12:
                    if obs_cnt[x] == 0:
                        phase[i] = IDLE
                        eta[i] = 0
                        cmds[i] = 1
                        continue
                    eta[i] = 0
                continue  # delayed: retry (GO)
            # arrived: pop the departed cell's entry (repair-tolerant)
            c = loc[i]
            if stampv[c] == stamp_val:
                e = head[c]
                while e >= 0 and ent_agent[e] < 0:
                    e = ent_next[e]
                if e >= 0 and ent_agent[e] == i:
                    nx = ent_next[e]
                    while nx >= 0 and ent_agent[nx] < 0:
                        nx = ent_next[nx]
                    if nx >= 0:
                        head[c] = nx
                    else:
                        stampv[c] = 0
                else:
                    while e >= 0:
                        if ent_agent[e] == i:
                            ent_agent[e] = -1
                            break
                        e = ent_next[e]
            loc[i] = nl
            mhead[i] += 1
            phase[i] = IDLE
        elif ph == TURNING:
            no = obs_a[x]
            if no == ori[i]:
                eta[i] -= 1
                if eta[i] < -12:
                    if obs_cnt[x] == 0:
                        phase[i] = IDLE
                        eta[i] = 0
                        cmds[i] = 1
                        continue
                    eta[i] = 0
                continue
            ori[i] = no
            mhead[i] += 1
            phase[i] = IDLE

    # ---- decisions for idle agents ---------------------------------------
    for i in range(n):
        if phase[i] != IDLE:
            continue
        if mhead[i] >= mlen[i]:
            cmds[i] = 1  # empty queue: STOP
            continue
        v = mq[i, mhead[i]]
        if v != FW:
            phase[i] = TURNING
            eta[i] = d
            cmds[i] = 0
            continue
        tgt = loc[i] + delta[ori[i]]
        ok = False
        if stampv[tgt] != stamp_val:
            ok = True  # no visitors recorded: free
        else:
            e = head[tgt]
            while e >= 0 and ent_agent[e] < 0:
                e = ent_next[e]
            if e < 0 or ent_agent[e] == i:
                ok = True
        if ok:
            phase[i] = MOVING
            eta[i] = d
            cmds[i] = 0
        else:
            cmds[i] = 1


# ---------------------------------------------------------------------------
# executor
# ---------------------------------------------------------------------------


class pyExecutor:
    def __init__(self):
        self.env = None

    # ------------------------------------------------------------------
    def initialize(self, preprocess_time_limit: int):
        try:
            self._initialize(preprocess_time_limit)
        except Exception:
            import traceback

            traceback.print_exc(file=sys.stderr)

    def _initialize(self, preprocess_time_limit: int):
        sys.setswitchinterval(0.0005)
        env = self.env
        n = env.num_of_agents
        self.n = n
        V = env.rows * env.cols
        self.V = V
        self.delta = np.array([1, env.cols, -1, -env.cols], dtype=np.int64)
        self.act2int = {
            MAPF.Action.FW: 0,
            MAPF.Action.CR: 1,
            MAPF.Action.CCR: 2,
            MAPF.Action.W: 3,
            MAPF.Action.NA: 4,
        }
        A = MAPF.Action
        self.int2act = (A.FW, A.CR, A.CCR, A.W, A.NA)
        self.d = max(1, env.max_counter)
        tick_ms = max(1, env.action_time)
        self.window = (
            env.min_planner_communication_time // (tick_ms * self.d)
            + 1
            + int(os.environ.get("LORR_WIN_EXTRA", "0"))
        )
        QCAP = max(64, 2 * self.window + 8)
        self.QCAP = QCAP

        self.loc = np.zeros(n, dtype=np.int64)
        self.ori = np.zeros(n, dtype=np.int64)
        self.phase = np.zeros(n, dtype=np.int64)
        self.eta = np.zeros(n, dtype=np.int64)
        self.mq = np.zeros((n, QCAP), dtype=np.int8)
        self.mhead = np.zeros(n, dtype=np.int64)
        self.mlen = np.zeros(n, dtype=np.int64)
        self.cnt = np.zeros(n, dtype=np.int64)

        # double-buffered pooled TPG; each half must hold one episode's
        # bottom-up build (seeds + dests <= n*(window+1)) plus the next
        # episode's top-down plan appends (<= n*window) without collision
        half = n * (2 * QCAP + 4)
        self.half = half
        self.ent_agent = np.full(2 * half, -1, dtype=np.int64)
        self.ent_next = np.full(2 * half, -1, dtype=np.int64)
        self.heads = np.zeros((2, V), dtype=np.int64)
        self.tails = np.zeros((2, V), dtype=np.int64)
        self.stamps = np.zeros((2, V), dtype=np.int64)
        self.stamp_val = 1
        self.parity = 1
        self.first = True

        self._due = np.empty(n, dtype=np.int64)
        self._obs = np.empty(n, dtype=np.int64)
        self._obs_cnt = np.empty(n, dtype=np.int64)
        self._cmds = np.zeros(n, dtype=np.int8)
        self._keep = np.zeros(n, dtype=np.int64)
        self._out_loc = np.zeros(n, dtype=np.int64)
        self._out_ori = np.zeros(n, dtype=np.int64)
        self._plan_mat = np.zeros((n, QCAP), dtype=np.int8)
        self._plan_len = np.zeros(n, dtype=np.int64)
        self.core = None
        self._seen_seq = -1
        self._ep = 0
        self._resync_k = int(os.environ.get("LORR_RESYNC_K", "4"))
        self.dbg = {"go": 0, "stop": 0, "empty": 0, "reads": 0, "tick": 0}

        if NUMBA:  # compile now, in the (generous) preprocess budget
            self._warmup()

    def _warmup(self):
        n1 = 1
        loc = np.array([0], dtype=np.int64)
        ori = np.zeros(1, dtype=np.int64)
        cnt = np.zeros(1, dtype=np.int64)
        pm = np.zeros((1, 4), dtype=np.int8)
        pl = np.zeros(1, dtype=np.int64)
        mq = np.zeros((1, 8), dtype=np.int8)
        mh = np.zeros(1, dtype=np.int64)
        ml = np.zeros(1, dtype=np.int64)
        heads = np.zeros((2, 4), dtype=np.int64)
        tails = np.zeros((2, 4), dtype=np.int64)
        stamps = np.zeros((2, 4), dtype=np.int64)
        ea = np.full(40, -1, dtype=np.int64)
        en = np.full(40, -1, dtype=np.int64)
        delta = np.array([1, 2, -1, -2], dtype=np.int64)
        ol = np.zeros(1, dtype=np.int64)
        oo = np.zeros(1, dtype=np.int64)
        ok = np.zeros(1, dtype=np.int64)
        ph = np.zeros(1, dtype=np.int64)
        et = np.zeros(1, dtype=np.int64)
        _k_process(n1, 2, True, loc, ori, cnt, pm, pl, mq, mh, ml,
                   heads, tails, stamps, 1, 1, ea, en, 20, delta,
                   ol, oo, ok, ph, et, 3)
        due = np.empty(1, dtype=np.int64)
        _k_tick1(n1, ph, et, due)
        obs = np.zeros(1, dtype=np.int64)
        obsc = np.zeros(1, dtype=np.int64)
        cm = np.zeros(1, dtype=np.int8)
        _k_tick2(n1, 0, due, obs, obsc, loc, ori, ph, et, 3, mq, mh, ml,
                 heads[1], tails[1], stamps[1], 1, ea, en, delta, cm)

    # ------------------------------------------------------------------
    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        try:
            if DEBUG:
                import time as _t

                t0 = _t.monotonic()
                r = self._process(sync_time_limit, plan, staged_actions)
                print(
                    f"[proc-ms] {(_t.monotonic()-t0)*1000:.1f}",
                    file=sys.stderr, flush=True,
                )
                return r
            return self._process(sync_time_limit, plan, staged_actions)
        except Exception:
            import traceback

            traceback.print_exc(file=sys.stderr)
            try:
                return self._resync_fallback(staged_actions)
            except Exception:
                return [MAPF.State(0, -1, 0) for _ in range(self.n)]

    def _resync_fallback(self, staged_actions):
        """Rebuild all tracking from authoritative state (rare path)."""
        states = self.env.system_states
        n = self.n
        act2int = self.act2int
        for i in range(n):
            self.loc[i] = states[i].location
            self.ori[i] = states[i].orientation
            row = [act2int[a] for a in staged_actions[i]]
            L = min(len(row), self.QCAP)
            for t in range(L):
                self.mq[i, t] = row[t]
            self.mhead[i] = 0
            self.mlen[i] = L
            self.phase[i] = IDLE
            self.eta[i] = 0
        # fresh current-parity structure seeded with current cells
        self.stamp_val += 1
        par = self.parity
        base = par * self.half
        cur = base
        heads, tails, stamps = self.heads[par], self.tails[par], self.stamps[par]
        for i in range(n):
            c = int(self.loc[i])
            self.ent_agent[cur] = i
            self.ent_next[cur] = -1
            if stamps[c] == self.stamp_val:
                self.ent_next[tails[c]] = cur
                tails[c] = cur
            else:
                heads[c] = cur
                tails[c] = cur
                stamps[c] = self.stamp_val
            cur += 1
        return [
            MAPF.State(int(self.loc[i]), -1, int(self.ori[i]))
            for i in range(n)
        ]

    def _process(self, sync_time_limit: int, plan, staged_actions) -> list:
        env = self.env
        n = self.n
        states = env.system_states

        if self.core is None:
            try:
                import pyMAPFPlanner as hub

                self.core = hub.CORE
            except Exception:
                self.core = False

        # authoritative resync + in-flight counters.  The pybind boundary
        # dominates process cost at 10k agents, so a FULL resync (3 reads
        # x n) runs only every few episodes; in between we trust our own
        # tracking (kept honest by the per-tick verification reads) and
        # read counters only for agents that are mid-action in our view.
        loc = self.loc
        ori = self.ori
        cnt = self.cnt
        self._ep += 1
        phase = self.phase
        cnt[:] = 0
        for i in range(n):
            s = states[i]
            loc[i] = s.location
            ori[i] = s.orientation
            if phase[i] != IDLE:
                # counter only matters for agents mid-action in our view
                # (phase IDLE means no started action: tick2 sets phase on
                # every GO, and the overdue path verifies counter==0
                # before forcing IDLE)
                cnt[i] = s.counter.count

        # reconcile mirrors with the surviving staged prefixes: the sim
        # dropped completed actions from the front
        mhead = self.mhead
        mlen = self.mlen
        for i in range(n):
            k = (mlen[i] - mhead[i]) - len(staged_actions[i])
            if k > 0:
                mhead[i] += k

        # plan rows (shared-core fast path: planner-published matrix)
        plan_mat = self._plan_mat
        plan_len = self._plan_len
        got = False
        if self.core and not os.environ.get("LORR_NOSHARE"):
            mat = getattr(self.core, "last_plans_mat", None)
            seq = getattr(self.core, "last_plans_seq", -1)
            if mat is not None and mat.shape[0] == n and seq != self._seen_seq:
                w = min(mat.shape[1], plan_mat.shape[1])
                plan_mat[:, :w] = mat[:, :w]
                np.minimum(
                    getattr(self.core, "last_plans_len"),
                    w,
                    out=plan_len,
                )
                self._seen_seq = seq
                got = True
        if not got:
            act2int = self.act2int
            pa = plan.actions
            for i in range(n):
                row = pa[i]
                L = min(len(row), plan_mat.shape[1])
                for t in range(L):
                    plan_mat[i, t] = act2int[row[t]]
                plan_len[i] = L

        # flip parity: the structure built LAST episode becomes OLD
        self.parity = 1 - self.parity
        self.stamp_val += 1

        _k_process(
            n, int(self.window), self.first,
            loc, ori, cnt,
            plan_mat, plan_len,
            self.mq, mhead, mlen,
            self.heads, self.tails, self.stamps, self.stamp_val, self.parity,
            self.ent_agent, self.ent_next, self.half,
            self.delta,
            self._out_loc, self._out_ori, self._keep,
            self.phase, self.eta, self.d,
        )
        self.first = False

        # sync the simulator's staged vector to the kept mirror
        int2act = self.int2act
        mq = self.mq
        keep = self._keep
        for i in range(n):
            sa = staged_actions[i]
            L_sim = len(sa)
            k = int(keep[i])
            if k < L_sim:
                del sa[k:]
            elif k > L_sim:
                sa.extend([int2act[mq[i, t]] for t in range(L_sim, k)])

        if DEBUG:
            kept = int(keep.sum())
            print(
                f"[proc] kept={kept} avg={kept/max(1,n):.2f}",
                file=sys.stderr,
                flush=True,
            )
        out_loc = self._out_loc
        out_ori = self._out_ori
        return [
            MAPF.State(int(out_loc[i]), -1, int(out_ori[i])) for i in range(n)
        ]

    # ------------------------------------------------------------------
    def next_command(self, exec_time_limit: int) -> list:
        try:
            return self._next(exec_time_limit)
        except Exception:  # never crash: a STOP tick is always safe
            import traceback

            traceback.print_exc(file=sys.stderr)
            return [STOP] * self.n

    def _next(self, exec_time_limit: int) -> list:
        n = self.n
        due = self._due
        nd = _k_tick1(n, self.phase, self.eta, due)

        obs = self._obs
        obs_cnt = self._obs_cnt
        if nd:
            states = self.env.system_states
            phase = self.phase
            eta = self.eta
            for x in range(nd):
                i = int(due[x])
                s = states[i]
                if phase[i] == MOVING:
                    obs[x] = s.location
                else:
                    obs[x] = s.orientation
                # counter only matters on the overdue path
                obs_cnt[x] = s.counter.count if eta[i] - 1 < -12 else 1
            if DEBUG:
                self.dbg["reads"] += nd

        cmds = self._cmds
        cmds[:] = 0
        _k_tick2(
            n, nd, due, obs, obs_cnt,
            self.loc, self.ori, self.phase, self.eta, self.d,
            self.mq, self.mhead, self.mlen,
            self.heads[self.parity], self.tails[self.parity],
            self.stamps[self.parity], self.stamp_val,
            self.ent_agent, self.ent_next,
            self.delta,
            cmds,
        )

        out = [GO] * n
        stops = np.flatnonzero(cmds)
        for i in stops:
            out[i] = STOP
        if DEBUG:
            self.dbg["tick"] += 1
            self.dbg["stop"] += len(stops)
            self.dbg["go"] += n - len(stops)
            if self.dbg["tick"] % 100 == 0:
                print(f"[exec] {self.dbg}", file=sys.stderr, flush=True)
        return out
