#include <cassert>
#include <chrono>
#include <iostream>
#include <list>
#include <vector>

#include "TaskScheduler.h"

namespace {

Task make_task(int task_id, std::initializer_list<int> locations, int revealed = 0)
{
    std::list<int> path(locations.begin(), locations.end());
    return Task(task_id, path, revealed);
}

} // namespace

int main()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;

    env->rows = 3;
    env->cols = 3;
    env->num_of_agents = 2;
    env->map.assign(env->rows * env->cols, 0);
    env->curr_states = {
        State(0, 0, 0, 5),
        State(8, 0, 2, 5),
    };
    env->system_states = env->curr_states;
    env->start_states = env->curr_states;
    env->curr_task_schedule.assign(env->num_of_agents, -1);
    env->goal_locations.resize(env->num_of_agents);
    env->staged_actions.assign(env->num_of_agents, {});
    env->new_freeagents = {0, 1};
    env->new_tasks = {0, 1};
    env->plan_start_time = std::chrono::steady_clock::now();
    env->action_time = 100;
    env->max_counter = 5;
    env->min_planner_communication_time = 100;

    env->task_pool[0] = make_task(0, {1});
    env->task_pool[1] = make_task(1, {7});

    scheduler.initialize(1000);

    std::vector<int> proposed_schedule(env->num_of_agents, -1);
    scheduler.plan(200, proposed_schedule);

    assert(proposed_schedule.size() == 2);
    assert(proposed_schedule[0] == 0);
    assert(proposed_schedule[1] == 1);

    std::cout << "task_scheduler_default_path test passed" << std::endl;
    return 0;
}
