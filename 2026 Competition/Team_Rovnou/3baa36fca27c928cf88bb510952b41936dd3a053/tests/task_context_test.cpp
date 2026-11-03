// Standalone test for task-context projection into planner/executor shared env.
// Compiled by `make test-standalone`.
#include <cassert>

#include "TaskContext.h"

static Task make_task(int id, std::vector<int> locs, int next, int reveal,
                      int agent) {
    Task t;
    t.task_id = id;
    t.locations = locs;
    t.idx_next_loc = next;
    t.t_revealed = reveal;
    t.agent_assigned = agent;
    return t;
}

int main() {
    SharedEnvironment env;
    env.num_of_agents = 3;
    env.rows = 4;
    env.cols = 4;
    env.curr_task_schedule = {10, -1, 11};
    env.system_states.resize(3);
    env.system_states[0].location = 4;  // (1,0)
    env.system_states[1].location = 0;
    env.system_states[2].location = 1;  // (0,1)
    env.task_pool[10] = make_task(10, {8, 9}, 1, 5, 0);
    env.task_pool[11] = make_task(11, {3}, 0, 7, 2);
    env.task_pool[12] = make_task(12, {15}, 0, 8, -1);

    TaskContext::update_goal_locations_from_schedule(
        &env, env.curr_task_schedule);
    assert(env.goal_locations.size() == 3);
    assert(env.goal_locations[0].size() == 1);
    assert(env.goal_locations[0][0].first == 9);
    assert(env.goal_locations[0][0].second == 5);
    assert(env.goal_locations[1].empty());
    assert(env.goal_locations[2].size() == 1);
    assert(env.goal_locations[2][0].first == 3);
    assert(env.goal_locations[2][0].second == 7);

    const TaskContext::TickTaskContext ctx =
        TaskContext::build_tick_task_context(&env);
    assert(ctx.dist_to_goal == std::vector<int>({2, -1, 2}));
    assert(ctx.t_revealed == std::vector<int>({5, -1, 7}));
    assert(ctx.task_phase == std::vector<int>({1, -1, 0}));
    assert(ctx.task_queue_count == 1);
    assert(ctx.task_assigned_count == 2);
    assert(ctx.task_dist_sum == 4);

    env.curr_task_schedule = {99, -1, -1};
    TaskContext::update_goal_locations_from_schedule(
        &env, env.curr_task_schedule);
    assert(env.goal_locations[0].empty());
    assert(env.goal_locations[1].empty());
    assert(env.goal_locations[2].empty());

    return 0;
}
