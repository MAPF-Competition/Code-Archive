#include <cassert>
#include <iostream>
#include <unordered_map>
#include <vector>

#include "SotaScheduler.h"

namespace {

Task make_task(int id, std::vector<int> locations, int revealed, int next = 0, int completed = -1, int owner = -1)
{
    Task t;
    t.task_id = id;
    t.locations = std::move(locations);
    t.t_revealed = revealed;
    t.idx_next_loc = next;
    t.t_completed = completed;
    t.agent_assigned = owner;
    return t;
}

SharedEnvironment make_env(int rows, int cols, int agents, const std::string& name)
{
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.num_of_agents = agents;
    env.map_name = name;
    env.map.assign(rows * cols, 0);
    env.curr_timestep = 100;
    env.system_timestep = 100;
    env.max_counter = 10;
    env.action_time = 100;
    env.min_planner_communication_time = 1000;
    env.curr_states.resize(agents);
    env.system_states.resize(agents);
    env.start_states.resize(agents);
    env.curr_task_schedule.assign(agents, -1);
    env.goal_locations.resize(agents);
    for (int a = 0; a < agents; ++a) {
        const int loc = rows * cols == 0 ? -1 : (a % (rows * cols));
        env.curr_states[a] = State(loc, env.curr_timestep, 0, env.max_counter);
        env.system_states[a] = env.curr_states[a];
        env.start_states[a] = env.curr_states[a];
    }
    return env;
}

void init_scheduler(sota::SotaScheduler& scheduler, SharedEnvironment& env) { assert(scheduler.initialize(1000, &env)); }

void assert_schedule_valid(const SharedEnvironment& env, const std::vector<int>& schedule)
{
    assert(static_cast<int>(schedule.size()) == env.num_of_agents);
    std::unordered_map<int, int> owner;
    for (int a = 0; a < static_cast<int>(schedule.size()); ++a) {
        int tid = schedule[a];
        if (tid < 0) continue;
        auto it = env.task_pool.find(tid);
        assert(it != env.task_pool.end());
        const Task& t = it->second;
        assert(t.t_completed < 0);
        assert(t.t_revealed >= 0 && t.t_revealed <= std::max(env.curr_timestep, env.system_timestep));
        assert(t.idx_next_loc >= 0 && t.idx_next_loc < static_cast<int>(t.locations.size()));
        assert(t.locations[t.idx_next_loc] >= 0 && t.locations[t.idx_next_loc] < env.rows * env.cols);
        assert(env.map[t.locations[t.idx_next_loc]] == 0);
        if (t.idx_next_loc > 0) assert(t.agent_assigned == a);
        auto old = owner.find(tid);
        assert(old == owner.end() || old->second == a);
        owner[tid] = a;
    }
}

int count_task(const std::vector<int>& schedule, int task_id) { int c = 0; for (int tid : schedule) if (tid == task_id) ++c; return c; }

void test_duplicate_prevention()
{
    SharedEnvironment env = make_env(3, 4, 3, "scheduler-duplicate.map");
    env.task_pool[7] = make_task(7, {1}, 0);
    std::vector<int> proposed = {7, 7, -1};
    sota::SotaScheduler scheduler; init_scheduler(scheduler, env);
    assert(scheduler.plan(50, proposed, &env));
    assert_schedule_valid(env, proposed);
    assert(count_task(proposed, 7) == 1);
}

void test_invalid_task_filtering()
{
    SharedEnvironment env = make_env(3, 4, 4, "scheduler-invalid-filter.map");
    env.task_pool[1] = make_task(1, {1}, 0, 0, 120);
    env.task_pool[2] = make_task(2, {2}, 500);
    env.task_pool[3] = make_task(3, {999}, 0);
    std::vector<int> proposed = {1, 2, 3, 99999};
    sota::SotaScheduler scheduler; init_scheduler(scheduler, env);
    assert(scheduler.plan(50, proposed, &env));
    assert_schedule_valid(env, proposed);
    for (int tid : proposed) assert(tid == -1);
    assert(scheduler.last_run_summary().invalid_inputs_removed >= 4);
}

void test_preserve_open_and_inflight()
{
    SharedEnvironment env = make_env(3, 5, 3, "scheduler-preserve-open.map");
    env.task_pool[10] = make_task(10, {1, 2}, 0, 1, -1, 0);
    env.task_pool[11] = make_task(11, {3}, 0, 0, -1, 1);
    env.task_pool[12] = make_task(12, {4}, 0);
    env.curr_task_schedule[0] = 10;
    env.curr_task_schedule[1] = 11;
    std::vector<int> proposed = {-1, -1, -1};
    sota::SotaScheduler scheduler; init_scheduler(scheduler, env);
    assert(scheduler.plan(50, proposed, &env));
    assert_schedule_valid(env, proposed);
    assert(proposed[0] == 10);
    assert(proposed[1] == 11);
}

void test_context_distance_beats_manhattan()
{
    SharedEnvironment env = make_env(3, 5, 2, "scheduler-detour-distance.map");
    for (int c = 0; c < 4; ++c) env.map[5 + c] = 1;
    env.curr_states[0] = State(0, 100, 0, env.max_counter);
    env.curr_states[1] = State(14, 100, 2, env.max_counter);
    env.system_states = env.curr_states;
    env.start_states = env.curr_states;
    env.task_pool[20] = make_task(20, {10}, 100);
    env.task_pool[21] = make_task(21, {4}, 100);
    std::vector<int> proposed(2, -1);
    sota::SotaScheduler scheduler; init_scheduler(scheduler, env);
    assert(scheduler.plan(100, proposed, &env));
    assert_schedule_valid(env, proposed);
    assert(proposed[0] == 21);
    assert(proposed[1] == 20);
    assert(scheduler.last_run_summary().used_context_distance);
}

void test_large_n_uses_region_mode_or_time_guard()
{
    SharedEnvironment env = make_env(40, 50, 3201, "scheduler-large-region.map");
    for (int a = 0; a < env.num_of_agents; ++a) {
        const int loc = a % (env.rows * env.cols);
        env.curr_states[a] = State(loc, 100, a % 4, env.max_counter);
        env.system_states[a] = env.curr_states[a];
        env.start_states[a] = env.curr_states[a];
    }
    for (int t = 0; t < 64; ++t) env.task_pool[1000 + t] = make_task(1000 + t, {(t * 31) % (env.rows * env.cols)}, 0);
    std::vector<int> proposed(env.num_of_agents, -1);
    sota::SotaScheduler scheduler; init_scheduler(scheduler, env);
    assert(scheduler.plan(50, proposed, &env));
    assert_schedule_valid(env, proposed);
    assert(scheduler.last_run_summary().mode == sota::SchedulerAssignmentMode::LargeRegionLocal || scheduler.last_run_summary().mode == sota::SchedulerAssignmentMode::TimeGuardOnly);
}

void test_age_bonus_selects_stale_task()
{
    SharedEnvironment env = make_env(1, 10, 1, "scheduler-age-bonus.map");
    env.curr_timestep = 2000; env.system_timestep = 2000;
    env.curr_states[0] = State(0, 2000, 0, env.max_counter);
    env.system_states[0] = env.curr_states[0]; env.start_states[0] = env.curr_states[0];
    env.task_pool[30] = make_task(30, {9}, 0);
    env.task_pool[31] = make_task(31, {1}, 2000);
    std::vector<int> proposed(1, -1);
    sota::SotaScheduler scheduler; init_scheduler(scheduler, env);
    assert(scheduler.plan(50, proposed, &env));
    assert_schedule_valid(env, proposed);
    assert(proposed[0] == 30);
}

} // namespace

int main()
{
    test_duplicate_prevention();
    test_invalid_task_filtering();
    test_preserve_open_and_inflight();
    test_context_distance_beats_manhattan();
    test_large_n_uses_region_mode_or_time_guard();
    test_age_bonus_selects_stale_task();
    std::cout << "sota_scheduler test passed" << std::endl;
    return 0;
}
