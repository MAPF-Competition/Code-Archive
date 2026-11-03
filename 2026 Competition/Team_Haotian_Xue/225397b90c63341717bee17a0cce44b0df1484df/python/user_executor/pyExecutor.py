# """
# pyExecutor.py — Default naive Python Executor.

# process_new_plan pushes all plan actions to staged, truncates to 10,
# and propagates the terminal state from the agent's current location.
# """
# import MAPF
# import random

# MAX_STAGED = 10
# DELTA = {0: 1, 1: None, 2: -1, 3: None}  # filled in initialize


# class pyExecutor:
#     def __init__(self):
#         self.env = None

#     def initialize(self, preprocess_time_limit: int):
#         DELTA[1] = self.env.cols
#         DELTA[3] = -self.env.cols

#     def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
#         # Push all plan actions, then truncate to MAX_STAGED
#         for i in range(len(plan.actions)):
#             for a in plan.actions[i]:
#                 staged_actions[i].append(a)
#             if len(staged_actions[i]) > MAX_STAGED:
#                 del staged_actions[i][MAX_STAGED:]

#         # Propagate terminal state from current location through staged actions
#         predicted = []
#         cols = self.env.cols
#         rows = self.env.rows
#         env_map = self.env.map
#         for i in range(self.env.num_of_agents):
#             loc = self.env.curr_states[i].location
#             ori = self.env.curr_states[i].orientation
#             for a in staged_actions[i]:
#                 if a == MAPF.Action.FW:
#                     nxt = loc + DELTA[ori]
#                     nr, nc = divmod(nxt, cols)
#                     if 0 <= nr < rows and 0 <= nc < cols and env_map[nxt] == 0:
#                         loc = nxt
#                 elif a == MAPF.Action.CR:
#                     ori = (ori + 1) % 4
#                 elif a == MAPF.Action.CCR:
#                     ori = (ori + 3) % 4
#             predicted.append(MAPF.State(loc, -1, ori))
#         return predicted

#     def next_command(self, exec_time_limit: int) -> list:
#         return [
#             random.choice([MAPF.ExecutionCommand.GO, MAPF.ExecutionCommand.STOP])
#             for _ in range(self.env.num_of_agents)
#         ]

"""
pyExecutor.py -- TPG-based Python executor baseline for League of Robot Runners.

This is a Python port of the C++ default_executor.{h,cpp} baseline:
- stage a window of non-wait actions from the planner plan;
- build/maintain a Temporal Dependency Graph (TPG) over location visiting order;
- simulate a short no-delay execution window to predict future states;
- output GO/STOP commands each execution tick using the TPG.

Put this file at:
    python/user_executor/pyExecutor.py
and run lifelong with:
    --executorPython true
"""

from collections import defaultdict, deque
import MAPF


class pyExecutor:
    def __init__(self):
        self.env = None

        # tpg[location] = deque([agent_id, agent_id, ...])
        self.tpg = defaultdict(deque)
        self.temp_tpg = defaultdict(deque)

        self.previous_locations = []
        self.predicted_states = []
        self.window_size = 1
        self.first_execution = True

        # orientation: 0 east/right, 1 south/down, 2 west/left, 3 north/up
        # cols is filled in initialize()
        self.moves = [1, None, -1, None]

    # ------------------------------------------------------------------
    # Small utility helpers
    # ------------------------------------------------------------------
    def _clone_state(self, s):
        """Create a Python-side State copy so prediction does not mutate env states."""
        try:
            max_counter = s.counter.maxCount
        except Exception:
            max_counter = 10

        try:
            ns = MAPF.State(s.location, s.timestep, s.orientation, max_counter)
        except TypeError:
            ns = MAPF.State(s.location, s.timestep, s.orientation)

        # Best-effort preservation of extra fields. Some pybind builds expose
        # these as writable fields; some do not. The executor only relies on
        # location/orientation/timestep for prediction.
        try:
            ns.counter.count = s.counter.count
        except Exception:
            pass
        try:
            ns.delay = s.delay
        except Exception:
            pass
        try:
            ns.current_action = s.current_action
        except Exception:
            pass
        return ns

    def _clone_states(self, states):
        return [self._clone_state(states[i]) for i in range(len(states))]

    def _pop_agent_from_location(self, loc, agent_id):
        """Remove agent_id from the front of tpg[loc]; fall back to removing it wherever found."""
        q = self.tpg[loc]
        if q and q[0] == agent_id:
            q.popleft()
            return
        # Defensive fallback: avoids Python crashing if the C++ simulator and
        # TPG get slightly out of sync. It is intentionally conservative.
        try:
            q.remove(agent_id)
        except ValueError:
            pass

    def _ensure_current_occupancy(self, states):
        """Make sure every currently occupied location has its current agent at the TPG front."""
        for i in range(self.env.num_of_agents):
            loc = states[i].location
            q = self.tpg[loc]
            if not q:
                q.append(i)
            elif q[0] != i and i not in q:
                q.appendleft(i)

    def _plan_action(self, plan_actions, agent_id, timestep):
        """Safely read plan.actions[agent_id][timestep]; missing entries are treated as NA."""
        if agent_id >= len(plan_actions):
            return MAPF.Action.NA
        if timestep >= len(plan_actions[agent_id]):
            return MAPF.Action.NA
        return plan_actions[agent_id][timestep]

    # ------------------------------------------------------------------
    # Required Python executor API
    # ------------------------------------------------------------------
    def initialize(self, preprocess_time_limit: int):
        self.moves[1] = self.env.cols
        self.moves[3] = -self.env.cols

        denom = self.env.action_time * self.env.max_counter
        self.window_size = int(self.env.min_planner_communication_time / denom) + 1 if denom > 0 else 1
        if self.window_size < 1:
            self.window_size = 1

        self.previous_locations = [-1 for _ in range(self.env.num_of_agents)]

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        """
        Stage a window of planned non-wait actions in-place and return predicted states.

        Args:
            sync_time_limit: executor time budget, currently unused.
            plan: MAPF.Plan with plan.actions[agent_id][timestep].
            staged_actions: mutable C++ vector<vector<Action>> reference.
        """
        n = self.env.num_of_agents

        if len(self.predicted_states) != n:
            self.predicted_states = self._clone_states(self.env.system_states)

        # First call: initialize TPG from current occupied locations.
        if self.first_execution:
            for i in range(n):
                loc = self.env.curr_states[i].location
                if len(self.tpg[loc]) == 0:
                    self.tpg[loc].append(i)
            self.first_execution = False

        # Keep track of real locations for next_command().
        for i in range(n):
            self.previous_locations[i] = self.env.system_states[i].location

        plan_actions = plan.actions
        if len(plan_actions) == 0:
            return self._clone_states(self.env.system_states)

        # --------------------------------------------------------------
        # 1) Append up to window_size non-wait actions and record planned
        #    FW destination orders in the TPG.
        # --------------------------------------------------------------
        curr_states = self._clone_states(self.predicted_states)
        horizon = min(self.window_size, max((len(plan_actions[i]) for i in range(len(plan_actions))), default=0))

        for timestep in range(horizon):
            for i in range(n):
                action = self._plan_action(plan_actions, i, timestep)

                new_location = curr_states[i].location
                new_orientation = curr_states[i].orientation

                if action == MAPF.Action.FW:
                    new_location += self.moves[curr_states[i].orientation]
                    self.tpg[new_location].append(i)
                elif action == MAPF.Action.CR:
                    new_orientation = (curr_states[i].orientation + 1) % 4
                elif action == MAPF.Action.CCR:
                    new_orientation = (curr_states[i].orientation + 3) % 4

                curr_states[i].location = new_location
                curr_states[i].orientation = new_orientation
                curr_states[i].timestep += 1

                # Match the C++ baseline: do not stage W or NA.
                if action != MAPF.Action.NA and action != MAPF.Action.W:
                    staged_actions[i].append(action)

        # --------------------------------------------------------------
        # 2) Simulate a no-delay execution window under MCP/TPG and keep
        #    only the prefix that can be executed in that window.
        # --------------------------------------------------------------
        action_index = [0 for _ in range(n)]
        curr_states = self._clone_states(self.env.system_states)
        self.temp_tpg = defaultdict(deque)
        self._ensure_current_occupancy(curr_states)

        for t in range(self.window_size):
            pre_states = self._clone_states(curr_states)

            for i in range(n):
                if len(staged_actions[i]) <= action_index[i]:
                    curr_states[i].timestep += 1  # treat as wait
                    continue

                curr_action = staged_actions[i][action_index[i]]
                curr_location = curr_states[i].location
                curr_orientation = curr_states[i].orientation
                new_location = curr_location
                new_orientation = curr_orientation

                if curr_action == MAPF.Action.FW:
                    new_location = curr_location + self.moves[curr_orientation]
                    q = self.tpg[new_location]
                    if (not q) or q[0] == i:
                        action_index[i] += 1
                    else:
                        new_location = curr_location  # blocked by dependency
                elif curr_action == MAPF.Action.CR:
                    new_orientation = (curr_orientation + 1) % 4
                    action_index[i] += 1
                elif curr_action == MAPF.Action.CCR:
                    new_orientation = (curr_orientation + 3) % 4
                    action_index[i] += 1

                curr_states[i].location = new_location
                curr_states[i].orientation = new_orientation
                curr_states[i].timestep += 1

            # Clear dependencies for agents that moved.
            for i in range(n):
                if t == 0:
                    self.temp_tpg[pre_states[i].location].append(i)

                if pre_states[i].location != curr_states[i].location:
                    self._pop_agent_from_location(pre_states[i].location, i)
                    self.temp_tpg[curr_states[i].location].append(i)

        # Truncate staged_actions in-place to the executable prefix.
        for i in range(n):
            if action_index[i] < len(staged_actions[i]):
                del staged_actions[i][action_index[i]:]

        self.predicted_states = self._clone_states(curr_states)
        self.tpg = self.temp_tpg
        return self._clone_states(self.predicted_states)

    def next_command(self, exec_time_limit: int) -> list:
        """Return per-agent GO/STOP commands for the current execution tick."""
        n = self.env.num_of_agents

        # Update TPG based on actual movement since the previous tick.
        for i in range(n):
            prev_location = self.previous_locations[i]
            curr_location = self.env.system_states[i].location

            if prev_location == -1:
                self.previous_locations[i] = curr_location
                continue

            if prev_location != curr_location:
                self._pop_agent_from_location(prev_location, i)
                self.previous_locations[i] = curr_location

        return [self._mcp(i) for i in range(n)]

    def _mcp(self, agent_id: int):
        """Movement Control Policy for one agent."""
        if len(self.env.staged_actions[agent_id]) == 0:
            return MAPF.ExecutionCommand.STOP

        curr_action = self.env.staged_actions[agent_id][0]

        # Rotations are safe to attempt because they do not change location.
        if curr_action != MAPF.Action.FW:
            return MAPF.ExecutionCommand.GO

        curr_location = self.env.system_states[agent_id].location
        curr_orientation = self.env.system_states[agent_id].orientation
        next_location = curr_location + self.moves[curr_orientation]

        q = self.tpg[next_location]
        if (not q) or q[0] == agent_id:
            return MAPF.ExecutionCommand.GO
        return MAPF.ExecutionCommand.STOP