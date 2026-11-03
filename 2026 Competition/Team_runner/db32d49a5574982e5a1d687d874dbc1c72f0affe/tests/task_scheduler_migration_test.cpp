#include <chrono>
#include <cstdlib>
#include <initializer_list>
#include <iostream>
#include <list>
#include <stdexcept>
#include <vector>

#include "TaskScheduler.h"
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

void expect_true(bool condition, const std::string& message)
{
    if (!condition)
    {
        throw std::runtime_error(message);
    }
}

void test_greedy_unique_assignment()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 2);

    env->curr_states[0] = State(0, 0, 0, env->max_counter);
    env->curr_states[1] = State(8, 0, 2, env->max_counter);
    env->system_states = env->curr_states;
    env->start_states = env->curr_states;

    env->task_pool[0] = make_task(0, {1});
    env->task_pool[1] = make_task(1, {7});

    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::GREEDY);
    expect_true(schedule.size() == 2, "greedy path should return a full-sized schedule");
    expect_true(schedule[0] == 0, "greedy path should assign the closer task to agent 0");
    expect_true(schedule[1] == 1, "greedy path should assign the closer task to agent 1");
}

void test_hungarian_unique_assignment()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 2);

    env->curr_states[0] = State(0, 0, 0, env->max_counter);
    env->curr_states[1] = State(8, 0, 2, env->max_counter);
    env->system_states = env->curr_states;
    env->start_states = env->curr_states;

    env->task_pool[0] = make_task(0, {1});
    env->task_pool[1] = make_task(1, {7});

    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::HUNGARIAN);
    expect_true(schedule.size() == 2, "hungarian path should return a full-sized schedule");
    expect_true(schedule[0] == 0, "hungarian path should assign the closer task to agent 0");
    expect_true(schedule[1] == 1, "hungarian path should assign the closer task to agent 1");
}

void test_opened_task_is_not_reassigned()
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
    expect_true(schedule[0] == 0, "opened task should remain pinned to the incumbent");
    expect_true(schedule[1] == 1, "remaining task should stay available to the other agent");
}

void test_empty_task_pool_returns_minus_one()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 2);

    env->curr_states[0] = State(0, 0, 0, env->max_counter);
    env->curr_states[1] = State(8, 0, 2, env->max_counter);
    env->system_states = env->curr_states;
    env->start_states = env->curr_states;

    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::GREEDY);
    expect_true(schedule[0] == -1, "empty task pool should leave agent 0 idle");
    expect_true(schedule[1] == -1, "empty task pool should leave agent 1 idle");
}

void test_staged_prefix_changes_priority()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 2);

    env->curr_states[0] = State(1, 0, 0, env->max_counter);
    env->curr_states[1] = State(1, 0, 0, env->max_counter);
    env->system_states[0] = State(0, 0, 0, env->max_counter);
    env->system_states[1] = State(1, 0, 0, env->max_counter);
    env->system_states[0].counter.count = 2;
    env->system_states[0].current_action = Action::FW;
    env->start_states = env->curr_states;
    env->staged_actions[0] = {Action::FW};

    env->task_pool[0] = make_task(0, {2});

    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::GREEDY);
    expect_true(schedule[0] == -1, "staged prefix pressure should defer agent 0");
    expect_true(schedule[1] == 0, "staged prefix pressure should let agent 1 take the task");
}

void test_orientation_changes_first_step_cost()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 2);

    env->curr_states[0] = State(4, 0, 0, env->max_counter);
    env->curr_states[1] = State(4, 0, 2, env->max_counter);
    env->system_states = env->curr_states;
    env->start_states = env->curr_states;

    env->task_pool[0] = make_task(0, {5});

    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::GREEDY);
    expect_true(schedule[0] == 0, "orientation-favored agent should take the task");
    expect_true(schedule[1] == -1, "less favorable orientation should stay idle");
}

} // namespace

int main()
{
    try
    {
        test_greedy_unique_assignment();
        test_hungarian_unique_assignment();
        test_opened_task_is_not_reassigned();
        test_empty_task_pool_returns_minus_one();
        test_staged_prefix_changes_priority();
        test_orientation_changes_first_step_cost();
    }
    catch (const std::exception& error)
    {
        std::cerr << "task_scheduler_migration test failed: " << error.what() << std::endl;
        return EXIT_FAILURE;
    }

    std::cout << "task_scheduler_migration test passed" << std::endl;
    return EXIT_SUCCESS;
}
