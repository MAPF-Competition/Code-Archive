"""
pyMAPFPlanner.py — conservative no-chain zero-shot planner for LoRR/MAPF.

This planner is designed to work safely with Execution Track:
  - it returns one action per agent per planning call;
  - it never plans FW into a cell currently occupied by another agent;
  - it never relies on "the other robot will move out at the same time";
  - idle agents may move toward topology-based parking cells;
  - all choices are local/BFS-based and require no training.

The goal is not to beat a full PIBT planner, but to avoid invalid FW commands
and brittle occupied-chain deadlocks in the Python baseline.
"""

import collections
import math
import os
import MAPF

INF = 10 ** 9

# orientation: 0 east, 1 south, 2 west, 3 north
DELTA = {0: 1, 1: None, 2: -1, 3: None}

SAFE_STAY_SCORE = int(os.environ.get("PLANNER_SAFE_STAY_SCORE", "1"))
PARKING_BFS_LIMIT = int(os.environ.get("PLANNER_PARKING_BFS_LIMIT", "4000"))
DEBUG_PLANNER = os.environ.get("PLANNER_DEBUG", "0") == "1"


class pyMAPFPlanner:
    def __init__(self):
        self.env = None
        self.rows = 0
        self.cols = 0
        self.n = 0

        self.neighbors = []
        self.cell_degree = []
        self.parking_score = []
        self.free_cells = []

        self.goal_cache = {}
        self.cache_order = collections.deque()
        self.max_cache = 256

        self.wait = []
        self.last_locs = []
        self.last_oris = []

    # ------------------------------------------------------------------
    # Initialization
    # ------------------------------------------------------------------
    def initialize(self, preprocess_time_limit: int):
        self.rows = self.env.rows
        self.cols = self.env.cols
        self.n = self.env.num_of_agents
        DELTA[1] = self.cols
        DELTA[3] = -self.cols

        self.wait = [0] * self.n
        self.last_locs = [-1] * self.n
        self.last_oris = [-1] * self.n

        self._precompute_topology()

    def _ensure_size(self):
        n = self.env.num_of_agents
        if n != self.n:
            self.n = n
        while len(self.wait) < n:
            self.wait.append(0)
        while len(self.last_locs) < n:
            self.last_locs.append(-1)
        while len(self.last_oris) < n:
            self.last_oris.append(-1)

    # ------------------------------------------------------------------
    # Geometry
    # ------------------------------------------------------------------
    def _debug(self, msg: str):
        if DEBUG_PLANNER:
            try:
                print("[pyMAPFPlanner] " + msg, flush=True)
            except Exception:
                pass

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

    def _precompute_topology(self):
        total = self.rows * self.cols
        self.neighbors = [[] for _ in range(total)]
        self.cell_degree = [0] * total
        self.parking_score = [INF] * total
        self.free_cells = []

        for loc in range(total):
            if not self._valid_loc(loc):
                continue
            self.free_cells.append(loc)
            for d in (0, 1, 2, 3):
                nxt = loc + DELTA[d]
                if self._valid_move(loc, nxt):
                    self.neighbors[loc].append(nxt)
            self.cell_degree[loc] = len(self.neighbors[loc])

        near_junction = [False] * total
        for loc in self.free_cells:
            if self.cell_degree[loc] >= 3:
                near_junction[loc] = True
                for nb in self.neighbors[loc]:
                    near_junction[nb] = True

        for loc in self.free_cells:
            deg = self.cell_degree[loc]
            r, c = divmod(loc, self.cols)
            if deg <= 1:
                score = 0
            elif deg == 2:
                score = 8
            else:
                score = 100
            if near_junction[loc]:
                score += 8
            if r == 0 or c == 0 or r == self.rows - 1 or c == self.cols - 1:
                score -= 1
            self.parking_score[loc] = score

    def _dir_to(self, src, dst):
        diff = dst - src
        if diff == 1:
            return 0
        if diff == self.cols:
            return 1
        if diff == -1:
            return 2
        if diff == -self.cols:
            return 3
        return None

    def _turn_action(self, ori, desired):
        diff = (desired - ori) % 4
        if diff == 0:
            return MAPF.Action.FW
        if diff in (1, 2):
            return MAPF.Action.CR
        return MAPF.Action.CCR

    def _manhattan(self, a, b):
        ar, ac = divmod(a, self.cols)
        br, bc = divmod(b, self.cols)
        return abs(ar - br) + abs(ac - bc)

    def _goal_of(self, agent_id):
        try:
            goals = self.env.goal_locations[agent_id]
            if not goals:
                return None
            return MAPF.pair_first(goals[0])
        except Exception:
            return None

    # ------------------------------------------------------------------
    # BFS distances
    # ------------------------------------------------------------------
    def _dist_table(self, goal):
        if goal in self.goal_cache:
            return self.goal_cache[goal]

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

        self.goal_cache[goal] = dist
        self.cache_order.append(goal)
        while len(self.cache_order) > self.max_cache:
            old = self.cache_order.popleft()
            self.goal_cache.pop(old, None)
        return dist

    # ------------------------------------------------------------------
    # Parking for idle agents
    # ------------------------------------------------------------------
    def _safe_parking_cell(self, loc, forbidden):
        return self._valid_loc(loc) and loc not in forbidden and self.parking_score[loc] <= SAFE_STAY_SCORE

    def _find_parking_goal(self, start, forbidden, reserved):
        if not self._valid_loc(start):
            return None
        if self._safe_parking_cell(start, forbidden) and start not in reserved:
            return start

        q = collections.deque([start])
        seen = {start}
        expansions = 0
        best = None
        best_key = None

        while q and expansions < PARKING_BFS_LIMIT:
            u = q.popleft()
            expansions += 1

            if u != start and u not in forbidden and u not in reserved:
                key = (self.parking_score[u], self._manhattan(start, u), u)
                if best_key is None or key < best_key:
                    best = u
                    best_key = key
                    if self.parking_score[u] <= SAFE_STAY_SCORE:
                        return u

            for v in sorted(self.neighbors[u], key=lambda x: (self.parking_score[x], x)):
                if v not in seen:
                    seen.add(v)
                    q.append(v)

        return best

    # ------------------------------------------------------------------
    # Candidate generation
    # ------------------------------------------------------------------
    def _candidate_cells(self, agent_id, loc, ori, goal, occupied, is_parking):
        if loc == goal:
            return [loc]

        dist = self._dist_table(goal)
        base = dist[loc] if 0 <= loc < len(dist) else INF
        if base >= INF:
            base = self._manhattan(loc, goal)

        cand = []

        for nxt in self.neighbors[loc]:
            # Critical Execution-Track rule:
            # Do not assume the occupant will move out this tick.
            if occupied.get(nxt, 0) > 0:
                continue

            d = dist[nxt] if 0 <= nxt < len(dist) else INF
            if d >= INF:
                d = self._manhattan(nxt, goal)

            desired = self._dir_to(loc, nxt)
            turn_cost = 0.0
            if desired is not None:
                turn_cost = min((desired - ori) % 4, (ori - desired) % 4) * 0.20

            # Task agents prefer progress.  If stuck, allow small detours.
            detour = max(0, d - base)
            if is_parking:
                detour *= 0.10
                topo = 0.05 * self.parking_score[nxt]
            elif self.wait[agent_id] >= 5:
                detour *= 0.15
                topo = 0.0
            elif self.wait[agent_id] >= 2:
                detour *= 0.50
                topo = 0.0
            else:
                detour *= 3.00
                topo = 0.0

            tie = ((agent_id * 1103515245 + nxt * 12345 + getattr(self.env, "curr_timestep", 0)) & 0xFFFF) * 1e-7
            score = d + detour + turn_cost + topo + tie
            cand.append((score, nxt))

        cand.sort(key=lambda x: x[0])
        cells = [x for _, x in cand]

        # Waiting is always legal and is the final fallback.
        cells.append(loc)
        return cells

    def _cell_to_action(self, loc, ori, cell):
        if cell == loc:
            return MAPF.Action.W, loc, False
        desired = self._dir_to(loc, cell)
        if desired is None:
            return MAPF.Action.W, loc, False
        act = self._turn_action(ori, desired)
        if act == MAPF.Action.FW:
            return MAPF.Action.FW, cell, True
        return act, loc, False

    def _priority(self, agent_id, loc, goal, is_parking, demand):
        p = self.wait[agent_id] * 1000.0
        p += demand.get(loc, 0) * 2000.0
        if is_parking:
            p += 200.0 + max(0, self.parking_score[loc]) * 4.0
        else:
            p += 100.0
            p -= self._manhattan(loc, goal) * 2.0
        p -= agent_id * 1e-5
        return p

    # ------------------------------------------------------------------
    # Main planner
    # ------------------------------------------------------------------
    def plan(self, time_limit: int) -> list:
        self._ensure_size()

        n = self.env.num_of_agents
        states = self.env.curr_states

        locs = [-1] * n
        oris = [0] * n
        raw_goals = [None] * n
        occupied = collections.Counter()

        for i in range(n):
            try:
                s = states[i]
                if s is None or s.location < 0:
                    continue
                locs[i] = s.location
                oris[i] = s.orientation
                occupied[locs[i]] += 1
                raw_goals[i] = self._goal_of(i)
            except Exception:
                pass

        active_goal_cells = {g for g in raw_goals if g is not None}
        forbidden_parking = set(active_goal_cells)
        for i in range(n):
            if raw_goals[i] is not None and locs[i] >= 0:
                forbidden_parking.add(locs[i])

        logical_goals = [None] * n
        is_parking = [False] * n
        reserved_parking = set()

        for i in range(n):
            if locs[i] < 0:
                continue
            if raw_goals[i] is not None:
                logical_goals[i] = raw_goals[i]
            else:
                pg = self._find_parking_goal(locs[i], forbidden_parking, reserved_parking)
                if pg is not None:
                    logical_goals[i] = pg
                    is_parking[i] = True
                    reserved_parking.add(pg)

        # Update wait counters.
        for i in range(n):
            g = logical_goals[i]
            moving_needed = g is not None and locs[i] >= 0 and locs[i] != g
            if self.last_locs[i] == locs[i] and self.last_oris[i] == oris[i] and moving_needed:
                self.wait[i] = min(self.wait[i] + 1, 100)
            else:
                self.wait[i] = 0
            self.last_locs[i] = locs[i]
            self.last_oris[i] = oris[i]

        # Build candidate lists.
        candidates = {}
        for i in range(n):
            g = logical_goals[i]
            if locs[i] < 0 or g is None or locs[i] == g:
                candidates[i] = [locs[i]]
            else:
                candidates[i] = self._candidate_cells(i, locs[i], oris[i], g, occupied, is_parking[i])

        # Demand: first desired free cell from task agents.
        demand = collections.Counter()
        for i in range(n):
            if locs[i] < 0 or logical_goals[i] is None or locs[i] == logical_goals[i] or is_parking[i]:
                continue
            if candidates[i] and candidates[i][0] != locs[i]:
                demand[candidates[i][0]] += 1

        priorities = {}
        for i in range(n):
            if locs[i] < 0 or logical_goals[i] is None or locs[i] == logical_goals[i]:
                priorities[i] = -math.inf
            else:
                priorities[i] = self._priority(i, locs[i], logical_goals[i], is_parking[i], demand)

        # Initial proposal.
        action = [MAPF.Action.W] * n
        target = locs[:]
        moving = [False] * n
        choice = [0] * n

        for _ in range(4):
            for i in range(n):
                if locs[i] < 0 or logical_goals[i] is None or locs[i] == logical_goals[i]:
                    action[i], target[i], moving[i] = MAPF.Action.W, locs[i], False
                else:
                    idx = min(choice[i], len(candidates[i]) - 1)
                    action[i], target[i], moving[i] = self._cell_to_action(locs[i], oris[i], candidates[i][idx])

            losers = set()

            # Multiple agents cannot move to the same target cell.
            by_target = collections.defaultdict(list)
            for i in range(n):
                if moving[i]:
                    by_target[target[i]].append(i)
            for cell, agents in by_target.items():
                if len(agents) <= 1:
                    continue
                keep = max(agents, key=lambda a: priorities.get(a, -math.inf))
                for a in agents:
                    if a != keep:
                        losers.add(a)

            if not losers:
                break
            changed = False
            for a in losers:
                if choice[a] < len(candidates[a]) - 1:
                    choice[a] += 1
                    changed = True
                else:
                    action[a], target[a], moving[a] = MAPF.Action.W, locs[a], False
            if not changed:
                break

        final = []
        used_targets = set()
        for i in range(n):
            act = action[i]
            tgt = target[i]

            if act == MAPF.Action.FW:
                if not self._valid_move(locs[i], tgt):
                    act = MAPF.Action.W
                    tgt = locs[i]
                elif occupied.get(tgt, 0) > 0:
                    act = MAPF.Action.W
                    tgt = locs[i]
                elif tgt in used_targets:
                    act = MAPF.Action.W
                    tgt = locs[i]

            if act == MAPF.Action.FW:
                used_targets.add(tgt)

            final.append([act])

        return final
