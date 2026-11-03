#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <initializer_list>
#include <iostream>
#include <list>
#include <stdexcept>
#include <string>
#include <vector>

#include "TaskScheduler.h"
#include "custom_scheduler/scheduler_solver.h"
#include "custom_scheduler/settings.h"

namespace {

Task make_task(int task_id, std::initializer_list<int> locations, int revealed = 0)
{
    std::list<int> path(locations.begin(), locations.end());
    return Task(task_id, path, revealed);
}

void initialise_env(SharedEnvironment* env, int rows, int cols, int num_agents)
{
    env->rows = rows;
    env->cols = cols;
    env->num_of_agents = num_agents;
    env->map.assign(rows * cols, 0);
    env->curr_timestep = 0;
    env->system_timestep = 0;
    env->curr_states.assign(num_agents, State());
    env->system_states.assign(num_agents, State());
    env->start_states.assign(num_agents, State());
    env->curr_task_schedule.assign(num_agents, -1);
    env->goal_locations.resize(num_agents);
    env->staged_actions.assign(num_agents, {});
    env->new_freeagents.clear();
    env->new_tasks.clear();
    env->plan_start_time = std::chrono::steady_clock::now();
    env->action_time = 100;
    env->max_counter = 5;
    env->min_planner_communication_time = 100;
}

std::vector<int> run_schedule(TaskScheduler& scheduler, CustomScheduler::SchedulerType type)
{
    CustomScheduler::get_scheduler_type() = type;
    scheduler.env->plan_start_time = std::chrono::steady_clock::now();
    scheduler.initialize(1000);

    std::vector<int> proposed_schedule(scheduler.env->num_of_agents, -1);
    scheduler.plan(200, proposed_schedule);
    return proposed_schedule;
}

bool contains_id(const std::vector<uint32_t>& ids, uint32_t target)
{
    return std::find(ids.begin(), ids.end(), target) != ids.end();
}

void expect_true(bool condition, const std::string& message)
{
    if (!condition)
    {
        throw std::runtime_error(message);
    }
}

void test_unopened_assignment_reenters_candidate_pool()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 1);

    env.curr_states[0] = State(0, 0, 0, env.max_counter);
    env.system_states[0] = env.curr_states[0];
    env.start_states[0] = env.curr_states[0];
    env.curr_task_schedule[0] = 0;
    env.task_pool[0] = make_task(0, {1, 2});
    env.task_pool[0].agent_assigned = 0;
    env.task_pool[0].idx_next_loc = 0;

    CustomScheduler::SchedulerSolver solver(&env);
    solver.update();

    expect_true(contains_id(solver.get_free_robots(), 0), "unopened assigned robot should re-enter free_robots");
    expect_true(contains_id(solver.get_free_tasks(), 0), "unopened assigned task should re-enter free_tasks");
}

void test_opened_task_remains_pinned()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 2);

    env->curr_states[0] = State(1, 0, 0, env->max_counter);
    env->curr_states[1] = State(8, 0, 2, env->max_counter);
    env->system_states = env->curr_states;
    env->start_states = env->curr_states;
    env->curr_task_schedule[0] = 0;

    env->task_pool[0] = make_task(0, {0, 2});
    env->task_pool[0].agent_assigned = 0;
    env->task_pool[0].idx_next_loc = 1;
    env->task_pool[1] = make_task(1, {7});

    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::GREEDY);
    expect_true(schedule[0] == 0, "opened task should remain pinned to its current agent");
    expect_true(schedule[1] == 1, "free agent should keep competing for the remaining task");
}

void test_disturbance_surcharge_biases_equal_geometry()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 2);

    env.curr_states[0] = State(0, 0, 0, env.max_counter);
    env.curr_states[1] = State(0, 0, 0, env.max_counter);
    env.system_states = env.curr_states;
    env.start_states = env.curr_states;
    env.task_pool[0] = make_task(0, {1});

    CustomScheduler::SchedulerSolver solver(&env);
    solver.update();

    env.system_timestep = 1;
    env.system_states[0].delay.inDelay = true;
    solver.update();

    const uint64_t delayed_cost = solver.get_dist(0, 0);
    const uint64_t stable_cost = solver.get_dist(1, 0);
    expect_true(delayed_cost > stable_cost, "higher disturbance should increase assignment cost on equal geometry");
}

void test_all_unstable_fallback_preserves_base_ordering()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 2);

    env.curr_states[0] = State(0, 0, 0, env.max_counter);
    env.curr_states[1] = State(8, 0, 2, env.max_counter);
    env.system_states = env.curr_states;
    env.start_states = env.curr_states;
    env.task_pool[0] = make_task(0, {1});

    CustomScheduler::SchedulerSolver solver(&env);
    solver.update();

    env.system_timestep = 1;
    env.system_states[0].delay.inDelay = true;
    env.system_states[1].delay.inDelay = true;
    solver.update();

    const uint64_t closer_cost = solver.get_dist(0, 0);
    const uint64_t farther_cost = solver.get_dist(1, 0);
    expect_true(closer_cost < farther_cost, "fallback should preserve base ordering when all candidates are unstable");
}

} // namespace

int main()
{
    try
    {
        test_unopened_assignment_reenters_candidate_pool();
        test_opened_task_remains_pinned();
        test_disturbance_surcharge_biases_equal_geometry();
        test_all_unstable_fallback_preserves_base_ordering();
    }
    catch (const std::exception& error)
    {
        std::cerr << "task_scheduler_assignment_costing test failed: " << error.what() << std::endl;
        return EXIT_FAILURE;
    }

    std::cout << "task_scheduler_assignment_costing test passed" << std::endl;
    return EXIT_SUCCESS;
}
