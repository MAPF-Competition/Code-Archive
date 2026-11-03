"""
state_encoder.py — PRD Section 6.3: task-aware (agent, task) pair feature encoding.

Converts the live MAPF environment into (N_pairs, PAIR_FEAT) numpy arrays
for the PolicyNet scorer.

PAIR_FEAT layout (10 dims) — matches policy_net.PAIR_FEAT:
  0  dist_to_pick      normalized dist(agent_loc -> task_pickup)   ∈ [0,1]
  1  dist_pick_drop    normalized dist(pickup -> dropoff)           ∈ [0,1]
  2  agent_wait_frac   fraction of recent ticks agent waited        ∈ [0,1]
  3  agent_zone_r      coarse row zone of agent / (ZONES-1)         ∈ [0,1]
  4  agent_zone_c      coarse col zone of agent / (ZONES-1)         ∈ [0,1]
  5  task_zone_r       coarse row zone of pickup / (ZONES-1)        ∈ [0,1]
  6  task_zone_c       coarse col zone of pickup / (ZONES-1)        ∈ [0,1]
  7  zone_occupancy    normalized agent density in task's zone      ∈ [0,1]
  8  task_reveal_age   (now - reveal_time) / horizon                ∈ [0,1]
  9  tasks_in_zone     normalized #open tasks in pickup's zone      ∈ [0,1]
"""
from __future__ import annotations

import numpy as np
from collections import deque

from lrr_sched.congestion import ZONES, zone_of, occupancy_grid
from lrr_sched.distances  import DistanceOracle

WAIT_WINDOW = 20    # rolling window for wait_frac computation
PAIR_FEAT   = 10    # must match policy_net.PAIR_FEAT


class StateEncoder:
    """
    Maintains rolling per-agent wait history and encodes (agent, task) pair features.

    Typical usage inside pyTaskScheduler:
        enc = StateEncoder(env)
        enc.initialize()
        ...
        # on every plan() call:
        enc.note_new_tasks(env.new_tasks, timestep)
        feat = enc.encode_pairs(free_agent_ids, open_task_ids, timestep)
        # feat: (len(free_agent_ids), len(open_task_ids), PAIR_FEAT)
    """

    def __init__(self, env):
        self.env    = env
        self.oracle = DistanceOracle(env)
        self.cols   = env.cols
        self.rows   = env.rows
        self._wait_history: dict[int, deque] = {}
        self._task_reveal:  dict[int, int]   = {}
        # horizon: prefer simulation_time if available, fall back to 5000
        self._horizon = max(1, getattr(env, "simulation_time",
                              getattr(env, "num_of_tasks", 5000)))

    def initialize(self):
        n = getattr(self.env, "num_of_agents", 0)
        for i in range(n):
            self._wait_history[i] = deque([False] * WAIT_WINDOW, maxlen=WAIT_WINDOW)

    def record_actions(self, actions: list[int]):
        """Call after each execution tick; action 3 = Wait."""
        for i, a in enumerate(actions):
            hist = self._wait_history.get(i)
            if hist is not None:
                hist.append(a == 3)

    def note_new_tasks(self, task_ids, timestep: int):
        for tid in task_ids:
            if tid not in self._task_reveal:
                # prefer t_revealed from the task object if available
                try:
                    t_rev = self.env.task_pool[tid].t_revealed
                    self._task_reveal[tid] = t_rev if t_rev >= 0 else timestep
                except Exception:
                    self._task_reveal[tid] = timestep

    # ── main encoding ─────────────────────────────────────────────────────────
    def encode_pairs(self, free_agent_ids: list[int], open_task_ids: list[int],
                     timestep: int = -1) -> np.ndarray:
        if timestep < 0:
            timestep = getattr(self.env, "curr_timestep", 0)
        """
        Returns (na, nk, PAIR_FEAT) array.
        na = len(free_agent_ids),  nk = len(open_task_ids).
        """
        env    = self.env
        cols   = self.cols
        rows   = self.rows
        Z      = ZONES
        denom  = max(1, rows + cols)
        horiz  = self._horizon

        # zone occupancy grid for congestion feature
        all_locs   = [env.curr_states[i].location for i in range(env.num_of_agents)]
        occ_grid   = occupancy_grid(all_locs, cols, rows, Z)      # (Z*Z,)

        # per-task static features
        task_zones = []
        task_picks = []
        task_ages  = []
        for tid in open_task_ids:
            task = env.task_pool[tid]
            pick = _task_pickup(task)
            task_picks.append(pick)
            z    = zone_of(pick, cols, rows, Z)
            task_zones.append(z)
            age  = (timestep - self._task_reveal.get(tid, timestep)) / horiz
            task_ages.append(min(1.0, max(0.0, age)))

        # per-zone open-task count (normalized)
        zone_task_cnt = np.zeros(Z * Z, dtype=np.float32)
        for z in task_zones:
            zone_task_cnt[z] += 1.0
        max_tasks_per_zone = max(1.0, zone_task_cnt.max())
        zone_task_norm = zone_task_cnt / max_tasks_per_zone

        na = len(free_agent_ids)
        nk = len(open_task_ids)
        feat = np.zeros((na, nk, PAIR_FEAT), dtype=np.float32)

        for ai, aid in enumerate(free_agent_ids):
            a_loc   = env.curr_states[aid].location
            a_zone  = zone_of(a_loc, cols, rows, Z)
            a_zr    = (a_zone // Z) / max(1, Z - 1)
            a_zc    = (a_zone  % Z) / max(1, Z - 1)
            hist    = self._wait_history.get(aid, [])
            wf      = sum(hist) / max(1, len(hist))

            for ki in range(nk):
                pick     = task_picks[ki]
                z        = task_zones[ki]
                t_zr     = (z // Z) / max(1, Z - 1)
                t_zc     = (z  % Z) / max(1, Z - 1)
                d_pick   = self.oracle.h(a_loc, pick) / denom
                tid_k    = open_task_ids[ki]
                task_k   = env.task_pool[tid_k]
                mk_est   = self.oracle.task_makespan(a_loc, list(task_k.locations)) / denom
                occ      = float(occ_grid[z])
                age      = task_ages[ki]
                n_tasks  = float(zone_task_norm[z])

                feat[ai, ki] = [
                    min(1.0, d_pick),
                    min(1.0, mk_est),
                    wf,
                    a_zr,
                    a_zc,
                    t_zr,
                    t_zc,
                    occ,
                    age,
                    n_tasks,
                ]

        return feat    # (na, nk, PAIR_FEAT)

    def encode_flat(self, free_agent_ids: list[int], open_task_ids: list[int],
                    timestep: int = -1) -> tuple[np.ndarray, list[tuple[int, int]]]:
        """
        Returns (N, PAIR_FEAT) and list of (agent_idx, task_idx) pair indices.
        Flattens the (na, nk, PAIR_FEAT) tensor for batch inference.
        """
        feat_3d = self.encode_pairs(free_agent_ids, open_task_ids, timestep)
        na, nk, _ = feat_3d.shape
        feat_2d = feat_3d.reshape(na * nk, PAIR_FEAT)
        pairs = [(ai, ki) for ai in range(na) for ki in range(nk)]
        return feat_2d, pairs


# ── task location helpers ──────────────────────────────────────────────────────

def _task_pickup(task) -> int:
    if hasattr(task, 'locations') and task.locations:
        return task.locations[0]
    if hasattr(task, 'pickup'):
        return task.pickup
    return 0


def _task_dropoff(task) -> int:
    if hasattr(task, 'locations') and len(task.locations) > 1:
        return task.locations[-1]
    if hasattr(task, 'dropoff'):
        return task.dropoff
    return 0
