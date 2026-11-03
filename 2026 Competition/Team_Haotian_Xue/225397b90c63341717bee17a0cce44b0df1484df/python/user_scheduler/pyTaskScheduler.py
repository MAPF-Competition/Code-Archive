# """
# pyTaskScheduler.py — Start-Kit compatible distance-aware greedy scheduler.

# Drop-in replacement for:
#     python/user_scheduler/pyTaskScheduler.py

# It uses SharedEnvironment.task_pool[task_id].locations, which is the field exposed by
# current MAPF-Competition/Start-Kit Python bindings.
# """
# import time
# import MAPF


# class pyTaskScheduler:
#     def __init__(self):
#         self.env = None
#         self.free_agents = set()
#         self.free_tasks = set()
#         self.task_first_loc_cache = {}

#     def initialize(self, preprocess_time_limit: int):
#         self.free_agents.clear()
#         self.free_tasks.clear()
#         self.task_first_loc_cache.clear()

#     def _row_col(self, loc):
#         return divmod(int(loc), self.env.cols)

#     def _manhattan(self, a, b):
#         ar, ac = self._row_col(a)
#         br, bc = self._row_col(b)
#         return abs(ar - br) + abs(ac - bc)

#     def _first_task_location(self, task_id):
#         """Return the next unfinished location of a task from env.task_pool."""
#         task_id = int(task_id)
#         if task_id in self.task_first_loc_cache:
#             return self.task_first_loc_cache[task_id]

#         loc = None
#         try:
#             task = self.env.task_pool[task_id]
#             idx = int(task.idx_next_loc)
#             if idx < 0:
#                 idx = 0
#             if idx < len(task.locations):
#                 loc = int(task.locations[idx])
#             elif len(task.locations) > 0:
#                 loc = int(task.locations[0])
#         except Exception:
#             loc = None

#         self.task_first_loc_cache[task_id] = loc
#         return loc

#     def _desired_orientation(self, src, dst):
#         sr, sc = self._row_col(src)
#         dr, dc = self._row_col(dst)
#         rr, cc = dr - sr, dc - sc

#         if abs(cc) >= abs(rr) and cc != 0:
#             return 0 if cc > 0 else 2
#         if rr != 0:
#             return 1 if rr > 0 else 3
#         if cc != 0:
#             return 0 if cc > 0 else 2
#         return None

#     def _turn_cost(self, ori, desired):
#         if desired is None:
#             return 0
#         d = (desired - int(ori)) % 4
#         return min(d, 4 - d)

#     def _assignment_cost(self, agent_id, task_id):
#         loc = self._first_task_location(task_id)
#         if loc is None:
#             return 10**12 + int(task_id)

#         s = self.env.curr_states[int(agent_id)]
#         dist = self._manhattan(int(s.location), loc)
#         desired = self._desired_orientation(int(s.location), loc)
#         turn = self._turn_cost(int(s.orientation), desired)

#         # Distance dominates; turn and task_id are deterministic tie-breakers.
#         return dist * 10 + turn + (int(task_id) % 1000) * 1e-6

#     def plan(self, time_limit: int) -> list:
#         self.free_agents.update(int(a) for a in self.env.new_freeagents)
#         self.free_tasks.update(int(t) for t in self.env.new_tasks)

#         schedule = list(self.env.curr_task_schedule)

#         # Remove tasks already assigned to agents that are not free.
#         already_assigned = set()
#         for a, t in enumerate(schedule):
#             try:
#                 t_int = int(t)
#             except Exception:
#                 continue
#             if t_int >= 0 and a not in self.free_agents:
#                 already_assigned.add(t_int)
#         self.free_tasks.difference_update(already_assigned)

#         candidate_agents = [a for a in sorted(self.free_agents) if 0 <= a < len(schedule)]
#         if not candidate_agents or not self.free_tasks:
#             return schedule

#         start = time.perf_counter()
#         # Start-Kit timing is in milliseconds. Keep a reserve margin.
#         if time_limit and time_limit > 0:
#             deadline = start + max(0.001, 0.70 * float(time_limit) / 1000.0)
#         else:
#             deadline = start + 0.005

#         assigned_agents = []
#         remaining_tasks = set(self.free_tasks)

#         for agent_id in candidate_agents:
#             if not remaining_tasks:
#                 break

#             best_task = None
#             best_cost = None

#             for task_id in list(remaining_tasks):
#                 cost = self._assignment_cost(agent_id, task_id)
#                 if best_cost is None or cost < best_cost:
#                     best_cost = cost
#                     best_task = task_id
#                 if time.perf_counter() > deadline:
#                     break

#             if best_task is None:
#                 best_task = min(remaining_tasks)

#             schedule[agent_id] = int(best_task)
#             assigned_agents.append(agent_id)
#             remaining_tasks.discard(best_task)

#             if time.perf_counter() > deadline:
#                 break

#         for a in assigned_agents:
#             self.free_agents.discard(a)

#         self.free_tasks = remaining_tasks
#         return schedule


"""
pyTaskScheduler.py — Start-Kit compatible distance-aware greedy scheduler, v2.

Drop-in replacement for python/user_scheduler/pyTaskScheduler.py.

Fixes compared with the previous version:
1) when an agent appears in env.new_freeagents, clear its old schedule slot to -1
   before assigning a new task. This prevents a finished task id from being
   returned again and lingering in visualisation/logs;
2) do not cache task locations permanently, because task.idx_next_loc can change;
3) discard tasks whose next unfinished location cannot be read;
4) keep the same simple distance-aware greedy behaviour.
"""
import time
import MAPF


class pyTaskScheduler:
    def __init__(self):
        self.env = None
        self.free_agents = set()
        self.free_tasks = set()

    def initialize(self, preprocess_time_limit: int):
        self.free_agents.clear()
        self.free_tasks.clear()

    def _row_col(self, loc):
        return divmod(int(loc), self.env.cols)

    def _manhattan(self, a, b):
        ar, ac = self._row_col(a)
        br, bc = self._row_col(b)
        return abs(ar - br) + abs(ac - bc)

    def _next_task_location(self, task_id):
        """Return the next unfinished location of task_id, or None if unavailable/finished."""
        try:
            task = self.env.task_pool[int(task_id)]
            idx = int(task.idx_next_loc)
            if idx < 0:
                idx = 0
            if idx >= len(task.locations):
                return None
            return int(task.locations[idx])
        except Exception:
            return None

    def _desired_orientation(self, src, dst):
        sr, sc = self._row_col(src)
        dr, dc = self._row_col(dst)
        rr, cc = dr - sr, dc - sc
        if abs(cc) >= abs(rr) and cc != 0:
            return 0 if cc > 0 else 2
        if rr != 0:
            return 1 if rr > 0 else 3
        if cc != 0:
            return 0 if cc > 0 else 2
        return None

    def _turn_cost(self, ori, desired):
        if desired is None:
            return 0
        d = (int(desired) - int(ori)) % 4
        return min(d, 4 - d)

    def _assignment_cost(self, agent_id, task_id):
        loc = self._next_task_location(task_id)
        if loc is None:
            return None

        s = self.env.curr_states[int(agent_id)]
        agent_loc = int(s.location)
        dist = self._manhattan(agent_loc, loc)
        desired = self._desired_orientation(agent_loc, loc)
        turn = self._turn_cost(int(s.orientation), desired)
        return dist * 10 + turn + (int(task_id) % 1000) * 1e-6

    def plan(self, time_limit: int) -> list:
        # Newly free agents may still have their old task id in curr_task_schedule
        # at the scheduler boundary. We explicitly clear those slots below.
        self.free_agents.update(int(a) for a in self.env.new_freeagents)
        self.free_tasks.update(int(t) for t in self.env.new_tasks)

        schedule = list(self.env.curr_task_schedule)

        # Clear old task ids for all agents reported as free. This is the key fix
        # for finished tasks lingering in PlanViz/log schedule state.
        for a in list(self.free_agents):
            if 0 <= a < len(schedule):
                schedule[a] = -1

        # Drop tasks that are already assigned to non-free agents, and drop tasks
        # that look unavailable/finished from the local free pool.
        assigned_elsewhere = set()
        for a, t in enumerate(self.env.curr_task_schedule):
            if a in self.free_agents:
                continue
            try:
                t_int = int(t)
            except Exception:
                continue
            if t_int >= 0:
                assigned_elsewhere.add(t_int)

        self.free_tasks.difference_update(assigned_elsewhere)
        self.free_tasks = {t for t in self.free_tasks if self._next_task_location(t) is not None}

        candidate_agents = [a for a in sorted(self.free_agents) if 0 <= a < len(schedule)]
        if not candidate_agents or not self.free_tasks:
            return schedule

        start = time.perf_counter()
        if time_limit and time_limit > 0:
            deadline = start + max(0.001, 0.75 * float(time_limit) / 1000.0)
        else:
            deadline = start + 0.005

        assigned_agents = []
        remaining_tasks = set(self.free_tasks)

        for agent_id in candidate_agents:
            if not remaining_tasks:
                break

            best_task = None
            best_cost = None

            for task_id in list(remaining_tasks):
                cost = self._assignment_cost(agent_id, task_id)
                if cost is None:
                    remaining_tasks.discard(task_id)
                    continue
                if best_cost is None or cost < best_cost:
                    best_cost = cost
                    best_task = task_id
                if time.perf_counter() > deadline:
                    break

            if best_task is None:
                continue

            schedule[agent_id] = int(best_task)
            assigned_agents.append(agent_id)
            remaining_tasks.discard(best_task)

            if time.perf_counter() > deadline:
                break

        for a in assigned_agents:
            self.free_agents.discard(a)

        # Only keep truly unassigned tasks locally.
        self.free_tasks = remaining_tasks
        return schedule

