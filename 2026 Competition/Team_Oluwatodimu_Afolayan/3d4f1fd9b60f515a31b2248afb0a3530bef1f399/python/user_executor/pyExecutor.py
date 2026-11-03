import MAPF

MAX_STAGED = 1


class pyExecutor:
    def __init__(self):
        self.env = None

    def initialize(self, preprocess_time_limit: int):
        pass

    def process_new_plan(self, sync_time_limit: int, plan, staged_actions) -> list:
        for i in range(len(plan.actions)):
            for a in plan.actions[i]:
                if len(staged_actions[i]) < MAX_STAGED:
                    staged_actions[i].append(a)

        # Simulate from PHYSICAL position (system_states) through the full
        # staged buffer to get the true predicted end state.
        # curr_states is last call's prediction — don't use it here or
        # you compound errors each call.
        predicted = []
        for i in range(self.env.num_of_agents):
            loc = self.env.system_states[i].location
            ori = self.env.system_states[i].orientation
            for a in staged_actions[i]:
                if a == MAPF.Action.FW:
                    loc = self._sim_fwd(loc, ori)
                elif a == MAPF.Action.CR:
                    ori = (ori + 1) % 4
                elif a == MAPF.Action.CCR:
                    ori = (ori - 1) % 4
            predicted.append(MAPF.State(loc, -1, ori))

        return predicted

    def _sim_fwd(self, loc, ori):
        r, c = divmod(loc, self.env.cols)
        dr = [0, 1, 0, -1][ori]
        dc = [1, 0, -1, 0][ori]
        nr, nc = r + dr, c + dc
        if nr < 0 or nr >= self.env.rows:
            return loc
        if nc < 0 or nc >= self.env.cols:
            return loc
        nl = nr * self.env.cols + nc
        if self.env.map[nl] != 0:
            return loc
        return nl

    def next_command(self, exec_time_limit: int) -> list:
        return [MAPF.ExecutionCommand.GO for _ in range(self.env.num_of_agents)]