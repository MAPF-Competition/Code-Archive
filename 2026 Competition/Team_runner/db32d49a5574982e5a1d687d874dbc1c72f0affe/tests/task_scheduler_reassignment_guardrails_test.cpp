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

void expect_true(bool condition, const std::string& message)
{
    if (!condition)
    {
        throw std::runtime_error(message);
    }
}

void test_clear_start_win_reassigns_unopened_task()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 2);

    env.curr_states[0] = State(8, 0, 2, env.max_counter);
    env.curr_states[1] = State(0, 0, 0, env.max_counter);
    env.system_states = env.curr_states;
    env.start_states = env.curr_states;
    env.curr_task_schedule[0] = 0;

    env.task_pool[0] = make_task(0, {1, 2});
    env.task_pool[0].agent_assigned = 0;
    env.task_pool[0].idx_next_loc = 0;

    TaskScheduler scheduler(new SharedEnvironment(env));
    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::GREEDY);
    expect_true(schedule[1] == 0, "clear start-phase win should reassign unopened task to challenger");
}

void test_tiny_win_is_blocked_by_margin()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 2);

    env.curr_states[0] = State(0, 0, 0, env.max_counter);
    env.curr_states[1] = State(1, 0, 0, env.max_counter);
    env.system_states = env.curr_states;
    env.start_states = env.curr_states;
    env.curr_task_schedule[0] = 0;

    env.task_pool[0] = make_task(0, {2, 5});
    env.task_pool[0].agent_assigned = 0;
    env.task_pool[0].idx_next_loc = 0;

    TaskScheduler scheduler(new SharedEnvironment(env));
    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::GREEDY);
    expect_true(schedule[0] == 0, "tiny start win should not steal unopened incumbent task");
}

void test_unstable_incumbent_lowers_threshold()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 2);

    env.curr_states[0] = State(0, 0, 0, env.max_counter);
    env.curr_states[1] = State(1, 0, 0, env.max_counter);
    env.system_states = env.curr_states;
    env.start_states = env.curr_states;
    env.curr_task_schedule[0] = 0;
    env.system_timestep = 1;
    env.system_states[0].delay.inDelay = true;

    env.task_pool[0] = make_task(0, {2, 5});
    env.task_pool[0].agent_assigned = 0;
    env.task_pool[0].idx_next_loc = 0;

    TaskScheduler scheduler(new SharedEnvironment(env));
    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::GREEDY);
    expect_true(schedule[1] == 0, "unstable incumbent should lower threshold enough for challenger to take task");
}

void test_recent_reassignment_blocks_ping_pong()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 2);

    env->curr_states[0] = State(8, 0, 2, env->max_counter);
    env->curr_states[1] = State(0, 0, 0, env->max_counter);
    env->system_states = env->curr_states;
    env->start_states = env->curr_states;
    env->curr_task_schedule[1] = 0;

    env->task_pool[0] = make_task(0, {1, 2});
    env->task_pool[0].agent_assigned = 1;
    env->task_pool[0].idx_next_loc = 0;

    scheduler.my_scheduler.solver.update();

    env->system_timestep = 1;
    env->curr_task_schedule[0] = 0;
    env->curr_task_schedule[1] = -1;
    env->task_pool[0].agent_assigned = 0;
    scheduler.my_scheduler.solver.update();

    const auto guardrail = scheduler.my_scheduler.solver.get_reassignment_guardrail_snapshot(0);
    expect_true(guardrail.cooldown_ticks > 0, "recent reassignment should arm short cooldown on new incumbent");
    expect_true(guardrail.reassignment_count > 0, "recent reassignment should be counted");

    const auto schedule = run_schedule(scheduler, CustomScheduler::SchedulerType::GREEDY);
    expect_true(schedule[0] == 0, "short cooldown should block immediate ping-pong steal-back");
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
    expect_true(schedule[0] == 0, "opened task must remain pinned under Phase 4 guardrail");
    expect_true(schedule[1] == 1, "other tasks should still be assignable");
}

} // namespace

int main()
{
    try
    {
        test_clear_start_win_reassigns_unopened_task();
        test_tiny_win_is_blocked_by_margin();
        test_unstable_incumbent_lowers_threshold();
        test_recent_reassignment_blocks_ping_pong();
        test_opened_task_remains_pinned();
    }
    catch (const std::exception& error)
    {
        std::cerr << "task_scheduler_reassignment_guardrails test failed: " << error.what() << std::endl;
        return EXIT_FAILURE;
    }

    std::cout << "task_scheduler_reassignment_guardrails test passed" << std::endl;
    return EXIT_SUCCESS;
}
