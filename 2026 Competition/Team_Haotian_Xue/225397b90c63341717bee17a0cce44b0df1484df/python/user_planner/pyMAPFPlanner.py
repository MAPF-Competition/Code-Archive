# """
# pyMAPFPlanner.py — conflict-aware one-step Python Planner.

# This is a drop-in replacement for the default greedy planner.
# It keeps the official Python interface unchanged:
#     class pyMAPFPlanner
#     initialize(preprocess_time_limit)
#     plan(time_limit) -> list[list[MAPF.Action]]

# Main changes from the naive baseline:
# 1) Still plans one executable action per agent, which fits the LORR Python bridge.
# 2) Uses a PIBT-inspired priority order: agents that waited longer are planned first.
# 3) Scores FW/CR/CCR/W candidates instead of choosing only one Manhattan direction.
# 4) Reserves next cells and blocks simple vertex / edge-swap conflicts.
# 5) Falls back safely to W when no candidate is safe.
# """
# import MAPF

# # Orientation convention used by the official baseline:
# # 0: +1, 1: +cols, 2: -1, 3: -cols
# DELTA = {0: 1, 1: None, 2: -1, 3: None}


# class pyMAPFPlanner:
#     def __init__(self):
#         self.env = None
#         self.wait_count = []
#         self.last_goal = []

#     def initialize(self, preprocess_time_limit: int):
#         DELTA[1] = self.env.cols
#         DELTA[3] = -self.env.cols
#         self.wait_count = [0] * self.env.num_of_agents
#         self.last_goal = [None] * self.env.num_of_agents

#     # ---------- small compatibility helpers ----------

#     def _pair_first(self, x):
#         """Return first element from a C++ pair-like object or a Python sequence/int."""
#         try:
#             return MAPF.pair_first(x)
#         except Exception:
#             if isinstance(x, (tuple, list)) and len(x) > 0:
#                 return int(x[0])
#             return int(x)

#     def _goal(self, agent_id):
#         goals = self.env.goal_locations[agent_id]
#         if not goals:
#             return None
#         return self._pair_first(goals[0])

#     def _row_col(self, loc):
#         return divmod(int(loc), self.env.cols)

#     def _inside(self, loc):
#         loc = int(loc)
#         if loc < 0 or loc >= self.env.rows * self.env.cols:
#             return False
#         r, c = self._row_col(loc)
#         return 0 <= r < self.env.rows and 0 <= c < self.env.cols

#     def _free(self, loc):
#         return self._inside(loc) and self.env.map[int(loc)] == 0

#     def _manhattan(self, a, b):
#         ar, ac = self._row_col(a)
#         br, bc = self._row_col(b)
#         return abs(ar - br) + abs(ac - bc)

#     def _best_goal_orientation(self, loc, goal):
#         """Choose the orientation that most directly points from loc to goal."""
#         if goal is None:
#             return None
#         r, c = self._row_col(loc)
#         gr, gc = self._row_col(goal)
#         dr, dc = gr - r, gc - c

#         if abs(dc) >= abs(dr) and dc != 0:
#             return 0 if dc > 0 else 2
#         if dr != 0:
#             return 1 if dr > 0 else 3
#         if dc != 0:
#             return 0 if dc > 0 else 2
#         return None

#     def _orientation_turn_cost(self, ori, desired):
#         if desired is None:
#             return 0
#         d = (desired - ori) % 4
#         return min(d, 4 - d)

#     def _candidate_result(self, state, action):
#         """Return (next_location, next_orientation, valid_geometry)."""
#         loc = int(state.location)
#         ori = int(state.orientation)

#         if action == MAPF.Action.FW:
#             nxt = loc + DELTA[ori]
#             return nxt, ori, self._free(nxt)

#         if action == MAPF.Action.CR:
#             return loc, (ori + 1) % 4, True

#         if action == MAPF.Action.CCR:
#             return loc, (ori - 1) % 4, True

#         return loc, ori, True

#     # ---------- main planner ----------

#     def plan(self, time_limit: int) -> list:
#         n = self.env.num_of_agents
#         if len(self.wait_count) != n:
#             self.wait_count = [0] * n
#             self.last_goal = [None] * n

#         states = self.env.curr_states
#         actions = [[MAPF.Action.W] for _ in range(n)]

#         goals = [self._goal(i) for i in range(n)]

#         # Current occupancy. If several agents somehow share a cell, keep one of them.
#         occupied = {}
#         for i, s in enumerate(states):
#             occupied[int(s.location)] = i

#         # PIBT-inspired priority:
#         #   1) agents that have waited longer first
#         #   2) agents with an active goal before idle agents
#         #   3) closer agents first to finish short jobs quickly
#         def priority_key(i):
#             g = goals[i]
#             loc = int(states[i].location)
#             has_goal = 0 if g is not None and loc != g else 1
#             dist = self._manhattan(loc, g) if g is not None else 10**9
#             return (-self.wait_count[i], has_goal, dist, i)

#         order = sorted(range(n), key=priority_key)

#         reserved_next = {}       # next_loc -> agent_id
#         planned_next = {}        # agent_id -> next_loc
#         planned_edge = set()     # (from_loc, to_loc) for FW moves already accepted

#         # Planning candidates. W must stay last as a safe fallback.
#         candidate_actions = [MAPF.Action.FW, MAPF.Action.CR, MAPF.Action.CCR, MAPF.Action.W]

#         for i in order:
#             s = states[i]
#             curr = int(s.location)
#             ori = int(s.orientation)
#             goal = goals[i]

#             # No goal, or already at goal: stay unless the cell was somehow reserved;
#             # normally nobody can reserve an occupied unplanned cell.
#             if goal is None or curr == goal:
#                 chosen = MAPF.Action.W
#                 actions[i] = [chosen]
#                 reserved_next[curr] = i
#                 planned_next[i] = curr
#                 self.wait_count[i] = 0
#                 self.last_goal[i] = goal
#                 continue

#             desired_ori = self._best_goal_orientation(curr, goal)

#             best = None
#             best_score = None
#             best_next = curr
#             best_ori = ori

#             for act in candidate_actions:
#                 nxt, nori, valid = self._candidate_result(s, act)
#                 if not valid:
#                     continue

#                 # Vertex conflict: two agents cannot reserve the same next cell.
#                 if nxt in reserved_next and reserved_next[nxt] != i:
#                     continue

#                 # Edge swap conflict with an already planned FW move.
#                 if act == MAPF.Action.FW and (nxt, curr) in planned_edge:
#                     continue

#                 # Moving into a currently occupied cell is safe only if that occupant
#                 # has already planned to leave it. If the occupant is unplanned, avoid it.
#                 occ = occupied.get(nxt)
#                 if act == MAPF.Action.FW and occ is not None and occ != i:
#                     if occ not in planned_next or planned_next[occ] == nxt:
#                         continue

#                 # Score: lower is better.
#                 # Distance dominates, but turning toward the goal is useful too.
#                 dist = self._manhattan(nxt, goal)

#                 future_desired = self._best_goal_orientation(nxt, goal)
#                 turn_cost = self._orientation_turn_cost(nori, future_desired)

#                 if act == MAPF.Action.FW:
#                     action_penalty = 0
#                 elif act in (MAPF.Action.CR, MAPF.Action.CCR):
#                     action_penalty = 2
#                 else:
#                     action_penalty = 6

#                 # Small congestion penalty: prefer not to step into cells surrounded
#                 # by many occupied cells when distance is tied.
#                 congestion = 0
#                 for d in DELTA.values():
#                     nb = nxt + d
#                     if nb in occupied and occupied[nb] != i:
#                         congestion += 1

#                 # Prefer a rotation that points toward the goal.
#                 direct_bonus = 0
#                 if nori == desired_ori:
#                     direct_bonus = -1

#                 score = dist * 10 + turn_cost * 2 + action_penalty + congestion + direct_bonus

#                 if best_score is None or score < best_score:
#                     best_score = score
#                     best = act
#                     best_next = nxt
#                     best_ori = nori

#             if best is None:
#                 best = MAPF.Action.W
#                 best_next = curr
#                 best_ori = ori

#             actions[i] = [best]
#             reserved_next[best_next] = i
#             planned_next[i] = best_next
#             if best == MAPF.Action.FW and best_next != curr:
#                 planned_edge.add((curr, best_next))

#             # Update priority memory.
#             if best == MAPF.Action.W:
#                 self.wait_count[i] += 1
#             else:
#                 self.wait_count[i] = max(0, self.wait_count[i] - 1)

#             self.last_goal[i] = goal

#         return actions

"""
pyMAPFPlanner.py — smoother conflict-aware one-step Python planner.

Drop-in replacement for python/user_planner/pyMAPFPlanner.py.

Compared with the previous conflict-aware version:
1) keeps the official Start-Kit Python interface unchanged;
2) avoids illegal row-wrap forward moves at grid borders;
3) plans agents closer to their current goal earlier, which keeps traffic flow smoother;
4) still reserves next cells and blocks simple edge-swap conflicts;
5) uses wait_count only as a tie-breaker/fairness term instead of letting it dominate flow order.
"""
import MAPF

# Orientation convention used by the official baseline:
# 0: +1/east, 1: +cols/south, 2: -1/west, 3: -cols/north
DELTA = {0: 1, 1: None, 2: -1, 3: None}


class pyMAPFPlanner:
    def __init__(self):
        self.env = None
        self.wait_count = []

    def initialize(self, preprocess_time_limit: int):
        DELTA[1] = self.env.cols
        DELTA[3] = -self.env.cols
        self.wait_count = [0] * self.env.num_of_agents

    # ---------- compatibility / geometry helpers ----------

    def _pair_first(self, x):
        try:
            return int(MAPF.pair_first(x))
        except Exception:
            if isinstance(x, (tuple, list)) and len(x) > 0:
                return int(x[0])
            return int(x)

    def _goal(self, agent_id):
        goals = self.env.goal_locations[agent_id]
        if not goals:
            return None
        return self._pair_first(goals[0])

    def _row_col(self, loc):
        return divmod(int(loc), self.env.cols)

    def _inside(self, loc):
        loc = int(loc)
        return 0 <= loc < self.env.rows * self.env.cols

    def _free(self, loc):
        return self._inside(loc) and self.env.map[int(loc)] == 0

    def _forward_loc_if_valid(self, loc, ori):
        """Return next location for FW, or None if FW would wrap or hit the map boundary."""
        loc = int(loc)
        ori = int(ori)
        r, c = self._row_col(loc)

        if ori == 0:      # east
            if c + 1 >= self.env.cols:
                return None
            nxt = loc + 1
        elif ori == 1:    # south
            if r + 1 >= self.env.rows:
                return None
            nxt = loc + self.env.cols
        elif ori == 2:    # west
            if c - 1 < 0:
                return None
            nxt = loc - 1
        else:             # north
            if r - 1 < 0:
                return None
            nxt = loc - self.env.cols

        return nxt if self._free(nxt) else None

    def _manhattan(self, a, b):
        ar, ac = self._row_col(a)
        br, bc = self._row_col(b)
        return abs(ar - br) + abs(ac - bc)

    def _best_goal_orientation(self, loc, goal):
        if goal is None:
            return None
        r, c = self._row_col(loc)
        gr, gc = self._row_col(goal)
        dr, dc = gr - r, gc - c

        if abs(dc) >= abs(dr) and dc != 0:
            return 0 if dc > 0 else 2
        if dr != 0:
            return 1 if dr > 0 else 3
        if dc != 0:
            return 0 if dc > 0 else 2
        return None

    def _turn_cost(self, ori, desired):
        if desired is None:
            return 0
        d = (int(desired) - int(ori)) % 4
        return min(d, 4 - d)

    def _candidate_result(self, state, action):
        loc = int(state.location)
        ori = int(state.orientation)

        if action == MAPF.Action.FW:
            nxt = self._forward_loc_if_valid(loc, ori)
            if nxt is None:
                return loc, ori, False
            return nxt, ori, True
        if action == MAPF.Action.CR:
            return loc, (ori + 1) % 4, True
        if action == MAPF.Action.CCR:
            return loc, (ori + 3) % 4, True
        return loc, ori, True

    # ---------- main planner ----------

    def plan(self, time_limit: int) -> list:
        n = self.env.num_of_agents
        if len(self.wait_count) != n:
            self.wait_count = [0] * n

        states = self.env.curr_states
        goals = [self._goal(i) for i in range(n)]
        actions = [[MAPF.Action.W] for _ in range(n)]

        occupied = {}
        for i, s in enumerate(states):
            occupied[int(s.location)] = i

        def priority_key(i):
            g = goals[i]
            loc = int(states[i].location)
            active = 0 if g is not None and loc != g else 1
            dist = self._manhattan(loc, g) if g is not None else 10**9
            # Flow first: agents closer to their current goal move earlier.
            # wait_count is only a small fairness tie-breaker, so rear agents do not
            # repeatedly jump ahead of front agents and create stop-and-go motion.
            fairness = -min(self.wait_count[i], 20) * 0.01
            return (active, dist + fairness, i)

        order = sorted(range(n), key=priority_key)

        reserved_next = {}
        planned_next = {}
        planned_edge = set()
        candidate_actions = [MAPF.Action.FW, MAPF.Action.CR, MAPF.Action.CCR, MAPF.Action.W]

        for i in order:
            s = states[i]
            curr = int(s.location)
            ori = int(s.orientation)
            goal = goals[i]

            if goal is None or curr == goal:
                actions[i] = [MAPF.Action.W]
                reserved_next[curr] = i
                planned_next[i] = curr
                self.wait_count[i] = 0
                continue

            desired_ori = self._best_goal_orientation(curr, goal)
            best_action = None
            best_next = curr
            best_score = None

            for act in candidate_actions:
                nxt, nori, valid = self._candidate_result(s, act)
                if not valid:
                    continue

                # Vertex reservation.
                if nxt in reserved_next and reserved_next[nxt] != i:
                    continue

                # Edge swap with an already accepted FW move.
                if act == MAPF.Action.FW and (nxt, curr) in planned_edge:
                    continue

                # Do not move into an occupied cell unless its occupant has already
                # planned to leave that cell in this same one-step plan.
                occ = occupied.get(nxt)
                if act == MAPF.Action.FW and occ is not None and occ != i:
                    if occ not in planned_next or planned_next[occ] == nxt:
                        continue

                dist = self._manhattan(nxt, goal)
                future_desired = self._best_goal_orientation(nxt, goal)
                turn = self._turn_cost(nori, future_desired)

                if act == MAPF.Action.FW:
                    action_penalty = 0
                elif act in (MAPF.Action.CR, MAPF.Action.CCR):
                    action_penalty = 2
                else:
                    action_penalty = 8

                direct_bonus = -1 if nori == desired_ori else 0

                congestion = 0
                for d in DELTA.values():
                    nb = nxt + d
                    if nb in occupied and occupied[nb] != i:
                        congestion += 1

                score = dist * 10 + turn * 2 + action_penalty + congestion + direct_bonus

                if best_score is None or score < best_score:
                    best_score = score
                    best_action = act
                    best_next = nxt

            if best_action is None:
                best_action = MAPF.Action.W
                best_next = curr

            actions[i] = [best_action]
            reserved_next[best_next] = i
            planned_next[i] = best_next
            if best_action == MAPF.Action.FW and best_next != curr:
                planned_edge.add((curr, best_next))

            if best_action == MAPF.Action.W:
                self.wait_count[i] += 1
            else:
                self.wait_count[i] = max(0, self.wait_count[i] - 1)

        return actions
