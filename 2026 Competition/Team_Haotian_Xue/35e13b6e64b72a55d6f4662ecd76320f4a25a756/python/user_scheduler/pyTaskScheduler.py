"""
pyTaskScheduler.py — bootstrap zero-shot scheduler for LoRR/MAPF.

Purpose:
  - assign tasks immediately at t=0 even when env.new_tasks is empty;
  - keep existing assignments;
  - prefer nearest reachable task if task locations are exposed;
  - otherwise fall back to deterministic lowest-task-id assignment.

The log line "task locations unavailable" is not fatal: it only means the Python
binding did not expose task coordinates, so distance-based matching cannot be
used and deterministic fallback is used.
"""

import collections
import os
import sys
import MAPF

INF = 10 ** 9

MAX_TASK_CANDIDATES = int(os.environ.get("SCHED_MAX_TASK_CANDIDATES", "512"))
SOFT_MAX_DIST = int(os.environ.get("SCHED_SOFT_MAX_DIST", "180"))
SKIP_UNREACHABLE = os.environ.get("SCHED_SKIP_UNREACHABLE", "1") != "0"
BOOTSTRAP_ALL_TASKS = os.environ.get("SCHED_BOOTSTRAP_ALL_TASKS", "1") != "0"
SCHED_DEBUG = os.environ.get("SCHED_DEBUG", "0") == "1"


class pyTaskScheduler:
    def __init__(self):
        self.env = None
        self.free_agents = set()
        self.free_tasks = set()

        self.rows = 0
        self.cols = 0
        self.neighbors = []
        self.dist_cache = {}
        self.cache_order = collections.deque()
        self.max_cache = 256

        self.bootstrap_done = False
        self.plan_calls = 0

    def initialize(self, preprocess_time_limit: int):
        self.rows = getattr(self.env, "rows", 0)
        self.cols = getattr(self.env, "cols", 0)
        self._precompute_neighbors()

    def _debug(self, msg):
        if SCHED_DEBUG:
            try:
                print("[pyTaskScheduler] " + str(msg), file=sys.stderr, flush=True)
            except Exception:
                pass

    # ------------------------------------------------------------------
    # Static map / distance helpers
    # ------------------------------------------------------------------
    def _valid_loc(self, loc):
        try:
            return 0 <= loc < self.rows * self.cols and self.env.map[loc] == 0
        except Exception:
            return False

    def _valid_move(self, src, dst):
        if not self._valid_loc(src) or not self._valid_loc(dst):
            return False
        sr, sc = divmod(src, self.cols)
        dr, dc = divmod(dst, self.cols)
        return abs(sr - dr) + abs(sc - dc) == 1

    def _precompute_neighbors(self):
        total = self.rows * self.cols if self.rows and self.cols else 0
        self.neighbors = [[] for _ in range(total)]
        if total <= 0:
            return
        for loc in range(total):
            if not self._valid_loc(loc):
                continue
            for d in (1, self.cols, -1, -self.cols):
                nxt = loc + d
                if self._valid_move(loc, nxt):
                    self.neighbors[loc].append(nxt)

    def _dist_table_to_goal(self, goal):
        if goal in self.dist_cache:
            return self.dist_cache[goal]

        total = self.rows * self.cols
        dist = [INF] * total
        if not self._valid_loc(goal):
            return dist

        q = collections.deque([goal])
        dist[goal] = 0
        while q:
            u = q.popleft()
            for v in self.neighbors[u]:
                if dist[v] == INF:
                    dist[v] = dist[u] + 1
                    q.append(v)

        self.dist_cache[goal] = dist
        self.cache_order.append(goal)
        while len(self.cache_order) > self.max_cache:
            old = self.cache_order.popleft()
            self.dist_cache.pop(old, None)
        return dist

    # ------------------------------------------------------------------
    # Task discovery
    # ------------------------------------------------------------------
    def _safe_iter_ids(self, obj):
        ids = set()
        if obj is None:
            return ids
        try:
            if isinstance(obj, dict):
                return {int(k) for k in obj.keys() if isinstance(k, int) and k >= 0}
        except Exception:
            pass
        try:
            for x in obj:
                if isinstance(x, int) and x >= 0:
                    ids.add(int(x))
        except Exception:
            pass
        return ids

    def _known_task_ids_from_env(self):
        env = self.env
        ids = set()

        for name in ("new_tasks", "free_tasks", "available_tasks", "unassigned_tasks", "task_ids"):
            if hasattr(env, name):
                try:
                    ids.update(self._safe_iter_ids(getattr(env, name)))
                except Exception:
                    pass

        for name in ("task_locations", "task_goal_locations", "task_goals", "tasks", "task_pool", "all_tasks", "task_info"):
            if hasattr(env, name):
                try:
                    obj = getattr(env, name)
                    if isinstance(obj, dict):
                        ids.update(k for k in obj.keys() if isinstance(k, int) and k >= 0)
                    else:
                        ln = len(obj)
                        if ln > 0:
                            ids.update(range(ln))
                except Exception:
                    pass

        for name in ("num_of_tasks", "num_tasks", "number_tasks", "task_count", "num_of_task", "numTask", "num_tasks_revealed"):
            if hasattr(env, name):
                try:
                    cnt = int(getattr(env, name))
                    if cnt > 0:
                        ids.update(range(cnt))
                except Exception:
                    pass

        return ids

    def _pair_first_safe(self, obj):
        try:
            return MAPF.pair_first(obj)
        except Exception:
            return None

    def _as_loc(self, obj):
        if obj is None:
            return None
        if isinstance(obj, int):
            return obj if self._valid_loc(obj) else None
        if isinstance(obj, (list, tuple)):
            if not obj:
                return None
            if isinstance(obj[0], int):
                return obj[0] if self._valid_loc(obj[0]) else None
            for item in obj:
                loc = self._as_loc(item)
                if loc is not None:
                    return loc
        loc = self._pair_first_safe(obj)
        if isinstance(loc, int) and self._valid_loc(loc):
            return loc
        for attr in ("location", "loc", "goal", "target", "target_location", "start", "pickup", "first"):
            if hasattr(obj, attr):
                try:
                    loc = self._as_loc(getattr(obj, attr))
                    if loc is not None:
                        return loc
                except Exception:
                    pass
        for attr in ("locations", "goal_locations", "goals", "targets", "waypoints"):
            if hasattr(obj, attr):
                try:
                    loc = self._as_loc(getattr(obj, attr))
                    if loc is not None:
                        return loc
                except Exception:
                    pass
        return None

    def _get_from_container(self, container, task_id):
        try:
            if isinstance(container, dict):
                return container.get(task_id, None)
            return container[task_id]
        except Exception:
            return None

    def _task_first_goal(self, task_id):
        for name in ("task_locations", "task_goal_locations", "task_goals", "tasks", "task_pool", "all_tasks", "task_info"):
            if hasattr(self.env, name):
                try:
                    obj = self._get_from_container(getattr(self.env, name), task_id)
                    loc = self._as_loc(obj)
                    if loc is not None:
                        return loc
                except Exception:
                    pass

        for name in ("get_task", "getTask", "get_task_location", "getTaskLocation", "get_task_goal", "getTaskGoal"):
            if hasattr(self.env, name):
                try:
                    obj = getattr(self.env, name)(task_id)
                    loc = self._as_loc(obj)
                    if loc is not None:
                        return loc
                except Exception:
                    pass
        return None

    # ------------------------------------------------------------------
    # Scheduling
    # ------------------------------------------------------------------
    def _agent_loc(self, agent_id):
        try:
            return self.env.curr_states[agent_id].location
        except Exception:
            return None

    def _assigned_tasks(self, schedule):
        res = set()
        for t in schedule:
            try:
                if int(t) >= 0:
                    res.add(int(t))
            except Exception:
                pass
        return res

    def _is_unassigned_agent(self, schedule, agent_id):
        try:
            return int(schedule[agent_id]) < 0
        except Exception:
            return True

    def _bootstrap(self, schedule):
        # Always infer free agents from current schedule.
        for a in range(len(schedule)):
            if self._is_unassigned_agent(schedule, a):
                self.free_agents.add(a)

        if not self.bootstrap_done:
            if BOOTSTRAP_ALL_TASKS:
                self.free_tasks.update(self._known_task_ids_from_env())
            self.bootstrap_done = True
            self._debug(
                "bootstrap: agents=%d tasks=%d sample_tasks=%s"
                % (len(self.free_agents), len(self.free_tasks), sorted(self.free_tasks)[:10])
            )

    def _fallback_assign(self, schedule, free_agents, free_tasks):
        assigned_agents = set()
        assigned_tasks = set()
        tasks = sorted(free_tasks)

        for a in sorted(free_agents):
            if not tasks:
                break
            t = tasks.pop(0)
            schedule[a] = t
            assigned_agents.add(a)
            assigned_tasks.add(t)

        self.free_agents.difference_update(assigned_agents)
        self.free_tasks.difference_update(assigned_tasks)
        return schedule

    def plan(self, time_limit: int) -> list:
        self.plan_calls += 1
        schedule = list(self.env.curr_task_schedule)

        self.free_agents.update(getattr(self.env, "new_freeagents", []))
        self.free_tasks.update(getattr(self.env, "new_tasks", []))

        self._bootstrap(schedule)

        assigned_now = self._assigned_tasks(schedule)
        self.free_tasks.difference_update(assigned_now)

        free_agents = {
            a for a in self.free_agents
            if 0 <= a < len(schedule) and self._is_unassigned_agent(schedule, a)
        }
        free_tasks = set(self.free_tasks)

        if self.plan_calls <= 3:
            self._debug(
                "call=%d free_agents=%d free_tasks=%d assigned_now=%d"
                % (self.plan_calls, len(free_agents), len(free_tasks), len(assigned_now))
            )

        if not free_agents or not free_tasks:
            return schedule

        task_candidates = sorted(free_tasks)[:MAX_TASK_CANDIDATES]
        task_goal = {}
        for t in task_candidates:
            loc = self._task_first_goal(t)
            if loc is not None:
                task_goal[t] = loc

        if not task_goal:
            self._debug("task locations unavailable; fallback lowest-id assignment")
            return self._fallback_assign(schedule, free_agents, free_tasks)

        pairs = []
        for t, goal in task_goal.items():
            dist = self._dist_table_to_goal(goal)
            for a in free_agents:
                loc = self._agent_loc(a)
                if loc is None or not self._valid_loc(loc):
                    continue
                d = dist[loc]
                if d >= INF:
                    if SKIP_UNREACHABLE:
                        continue
                    d = INF // 2
                score = d + max(0, d - SOFT_MAX_DIST) * 2
                pairs.append((score, d, a, t))

        if not pairs:
            self._debug("no reachable pairs; fallback lowest-id assignment")
            return self._fallback_assign(schedule, free_agents, free_tasks)

        pairs.sort(key=lambda x: (x[0], x[1], x[2], x[3]))

        assigned_agents = set()
        assigned_tasks = set()
        for _, _, a, t in pairs:
            if a in assigned_agents or t in assigned_tasks:
                continue
            if a not in free_agents or t not in free_tasks:
                continue
            schedule[a] = t
            assigned_agents.add(a)
            assigned_tasks.add(t)

        # Fallback for remaining agents/tasks not covered by exposed task goals.
        rem_agents = sorted(free_agents - assigned_agents)
        rem_tasks = sorted(free_tasks - assigned_tasks)
        for a in rem_agents:
            if not rem_tasks:
                break
            t = rem_tasks.pop(0)
            schedule[a] = t
            assigned_agents.add(a)
            assigned_tasks.add(t)

        self.free_agents.difference_update(assigned_agents)
        self.free_tasks.difference_update(assigned_tasks)

        if self.plan_calls <= 3:
            self._debug("assigned=%d remaining_tasks=%d" % (len(assigned_agents), len(self.free_tasks)))

        return schedule
