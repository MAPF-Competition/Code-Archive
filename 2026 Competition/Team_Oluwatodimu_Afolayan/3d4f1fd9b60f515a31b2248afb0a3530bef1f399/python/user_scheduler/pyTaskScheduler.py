import MAPF


class pyTaskScheduler:
    def __init__(self):
        self.env = None
        self.free_agents = set()
        self.free_tasks = set()

    def initialize(self, preprocess_time_limit: int):
        pass

    def plan(self, time_limit: int) -> list:
        self.free_agents.update(self.env.new_freeagents)
        self.free_tasks.update(self.env.new_tasks)

        schedule = list(self.env.curr_task_schedule)
        free_task_list = list(self.free_tasks)
        assigned_agents = []

        for agent_id in sorted(self.free_agents):
            if not free_task_list:
                break
            agent_loc = self.env.curr_states[agent_id].location
            ar, ac = divmod(agent_loc, self.env.cols)

            best_task = min(
                free_task_list,
                key=lambda tid: self._task_dist(ar, ac, tid)
            )

            schedule[agent_id] = best_task
            assigned_agents.append(agent_id)
            free_task_list.remove(best_task)

        self.free_tasks = set(free_task_list)
        for a in assigned_agents:
            self.free_agents.discard(a)

        return schedule

    def _task_dist(self, ar, ac, task_id):
        task = self.env.task_pool[task_id]
        task_loc = task.locations[task.idx_next_loc]  # already an int, no pair_first needed
        tr, tc = divmod(task_loc, self.env.cols)
        return abs(ar - tr) + abs(ac - tc)