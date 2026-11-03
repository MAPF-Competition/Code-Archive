"""
pyTaskScheduler.py — LoRR 2026 task scheduler (all-Python stack).

Strategy: greedy min-makespan assignment with spatial candidate pruning.

For every free agent we BFS (numba kernel shared with the planner core) from
the agent's predicted position to the K nearest cells hosting an available
task's next errand, then among the tasks at those cells pick the one with
the minimum full makespan estimate:

    score = true_walk_dist(agent, errand_1) + estimated_task_length

The task-length term matters: completion COUNT is the score, so short tasks
near the agent beat long tasks near the agent.  Task lengths are estimated
once per task (Manhattan legs — errand legs are agent-independent).

Bookkeeping is incremental: a mark array (count of available tasks per
cell) plus a cell -> [task_id] map, updated as tasks are revealed/assigned,
with lazy validation at pop and periodic full resyncs against env.task_pool.

This module also stamps the shared episode clock (Entry calls the scheduler
first, then the planner, within one wall-clock budget).
"""

import os
import sys
import time

import numpy as np

# The planner module is the shared hub (map graph, BFS kernels, budget).
sys.path.insert(0, "python/user_planner")

SCHED_FRAC = 0.30  # fraction of the episode budget the scheduler may use
RESYNC_EVERY = 40  # episodes between full availability rebuilds
K_CANDIDATES = 12  # nearest errand-cells examined per free agent


class pyTaskScheduler:
    def __init__(self):
        self.env = None
        self.core = None
        self.mark = None
        self.cell_tasks = {}
        self.task_len = {}
        self.episode = 0

    # ------------------------------------------------------------------
    def initialize(self, preprocess_time_limit: int):
        try:
            self._initialize(preprocess_time_limit)
        except Exception:
            import traceback

            traceback.print_exc(file=sys.stderr)

    def _initialize(self, preprocess_time_limit: int):
        import pyMAPFPlanner as hub

        self.hub = hub
        hub.CORE.build(self.env)
        self.core = hub.CORE
        # oversubscription guard: past a working density the map gridlocks
        # (free-push collapse measured at 26% static density on the
        # warehouse: 10k agents -> 206 tasks); cap how many agents hold a
        # task at once, the rest stay goal-less (yielding, pushable)
        cap_env = os.environ.get("LORR_ACTIVE_CAP", "auto")
        if cap_env == "auto":
            # corridor-dominated maps saturate far earlier (wh@10k: 206
            # uncapped, 660 at 16%, 1362 at ~8% of free cells)
            frac = 0.08 if getattr(self.core, "corridor_frac", 0) > 0.3 else 0.16
            self.active_cap = max(500, int(self.core.free_count * frac))
        else:
            self.active_cap = int(cap_env)
        self.mark = np.zeros(self.core.V, dtype=np.int32)
        self._kc = np.empty(K_CANDIDATES, dtype=np.int32)
        self._kd = np.empty(K_CANDIDATES, dtype=np.int32)
        self.n_avail = 0  # total available tasks (mark sum)
        self.skip_until = {}  # agent -> episode to retry after a futile scan
        # cap per-agent BFS extent on huge maps (a futile full-map scan on
        # 3.4M cells costs ~10ms; capped it costs well under 1ms)
        self.max_scan = min(self.core.V, 120_000)

    # ------------------------------------------------------------------
    def _task_length(self, task):
        tid = task.task_id
        length = self.task_len.get(tid)
        if length is None:
            cols = self.core.cols
            length = 0
            tl = task.locations
            prev = tl[0]
            for k in range(1, len(tl)):
                cur = tl[k]
                length += abs(cur // cols - prev // cols) + abs(
                    cur % cols - prev % cols
                )
                prev = cur
            self.task_len[tid] = length
        return length

    def _add_task(self, tid, task_pool):
        task = task_pool[tid]
        loc = task.locations[task.idx_next_loc]
        bucket = self.cell_tasks.get(loc)
        if bucket is None:
            self.cell_tasks[loc] = [tid]
        else:
            bucket.append(tid)
        self.mark[loc] += 1
        self.n_avail += 1
        self._task_length(task)

    def _resync(self, task_pool, schedule_set):
        """Rebuild availability from scratch (drift protection)."""
        self.mark[:] = 0
        self.cell_tasks = {}
        self.n_avail = 0
        for tid in task_pool:
            task = task_pool[tid]
            if task.agent_assigned == -1 and tid not in schedule_set:
                self._add_task(tid, task_pool)

    # ------------------------------------------------------------------
    def plan(self, time_limit: int) -> list:
        try:
            return self._plan(time_limit)
        except Exception:  # never crash the bridge: keep current schedule
            import traceback

            traceback.print_exc(file=sys.stderr)
            return list(self.env.curr_task_schedule)

    def _plan(self, time_limit: int) -> list:
        core = self.core
        core.start_episode(time_limit)
        deadline = core.deadline(SCHED_FRAC)
        self.episode += 1

        env = self.env
        n = env.num_of_agents
        task_pool = env.task_pool
        proposed = list(env.curr_task_schedule)

        if self.episode % RESYNC_EVERY == 1:
            self._resync(task_pool, {t for t in proposed if t >= 0})
        else:
            for tid in env.new_tasks:
                if tid in task_pool and task_pool[tid].agent_assigned == -1:
                    self._add_task(tid, task_pool)

        mark = self.mark
        cell_tasks = self.cell_tasks
        states = env.curr_states  # predicted post-window positions
        kc = self._kc
        kd = self._kd
        task_len = self.task_len

        skip_until = self.skip_until
        max_scan = self.max_scan
        n_active = sum(1 for t in proposed if t >= 0)
        for i in range(n):
            if proposed[i] >= 0:
                continue
            if n_active >= self.active_cap:
                break
            if self.n_avail <= 0:
                break  # nothing available anywhere
            if skip_until.get(i, 0) > self.episode:
                continue  # recent futile scan: back off
            if time.monotonic() > deadline:
                break
            start = states[i].location
            while True:
                found = core.k_marks(start, mark, kc, kd, max_scan)
                if found == 0:
                    skip_until[i] = self.episode + 3
                    break
                # best (dist_to_e1 + task_length) among candidate cells
                best_tid = -1
                best_score = 1 << 60
                best_cell = -1
                stale = False
                for x in range(found):
                    cell = int(kc[x])
                    bucket = cell_tasks.get(cell)
                    # drop stale bucket entries lazily
                    while bucket:
                        t = bucket[-1]
                        if t in task_pool and task_pool[t].agent_assigned == -1:
                            break
                        bucket.pop()
                        mark[cell] -= 1
                        self.n_avail -= 1
                        stale = True
                    if not bucket:
                        if bucket is not None:
                            del cell_tasks[cell]
                            mark[cell] = 0
                        continue
                    # shortest task in this bucket (buckets are small)
                    tbest = bucket[0]
                    lbest = task_len.get(tbest, 0)
                    for t in bucket:
                        lt = task_len.get(t, 0)
                        if lt < lbest:
                            tbest, lbest = t, lt
                    score = int(kd[x]) + lbest
                    if score < best_score:
                        best_score = score
                        best_tid = tbest
                        best_cell = cell
                if best_tid >= 0:
                    proposed[i] = best_tid
                    n_active += 1
                    bucket = cell_tasks[best_cell]
                    bucket.remove(best_tid)
                    mark[best_cell] -= 1
                    self.n_avail -= 1
                    if not bucket:
                        del cell_tasks[best_cell]
                        mark[best_cell] = 0
                    break
                if not stale:
                    break  # nothing reachable/available

        return proposed
