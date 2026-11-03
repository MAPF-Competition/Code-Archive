#include <chrono>
#include <cstdlib>
#include <initializer_list>
#include <iostream>
#include <list>
#include <stdexcept>
#include <string>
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

std::vector<int> run_schedule(TaskScheduler& scheduler, int time_limit)
{
    CustomScheduler::get_scheduler_type() = CustomScheduler::SchedulerType::GREEDY;
    scheduler.env->plan_start_time = std::chrono::steady_clock::now();
    std::vector<int> proposed_schedule(scheduler.env->num_of_agents, -1);
    scheduler.plan(time_limit, proposed_schedule);
    return proposed_schedule;
}

std::vector<int> run_schedule(TaskScheduler& scheduler, int time_limit, bool reset_plan_start_time)
{
    CustomScheduler::get_scheduler_type() = CustomScheduler::SchedulerType::GREEDY;
    if (reset_plan_start_time)
    {
        scheduler.env->plan_start_time = std::chrono::steady_clock::now();
    }

    std::vector<int> proposed_schedule(scheduler.env->num_of_agents, -1);
    scheduler.plan(time_limit, proposed_schedule);
    return proposed_schedule;
}

void expect_true(bool condition, const std::string& message)
{
    if (!condition)
    {
        throw std::runtime_error(message);
    }
}

void test_unstable_feedback_skips_lazy_refinement()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 1);

    env->curr_states[0] = State(0, 0, 0, env->max_counter);
    env->system_states[0] = env->curr_states[0];
    env->system_states[0].current_action = Action::FW;
    env->system_states[0].counter.count = 1;
    env->curr_states[0].current_action = Action::FW;
    env->curr_states[0].counter.count = 1;
    env->start_states[0] = env->curr_states[0];
    env->staged_actions[0] = {Action::FW};
    env->task_pool[0] = make_task(0, {1});

    scheduler.initialize(1000);
    scheduler.my_scheduler.solver.update();

    env->system_timestep = 20;
    env->plan_start_time = std::chrono::steady_clock::now();

    const auto schedule = run_schedule(scheduler, 200);
    const auto snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(schedule.size() == 1, "unstable round should still return a valid schedule vector");
    expect_true(snapshot.policy_applied, "budget policy should be applied");
    expect_true(snapshot.mode == CustomScheduler::SchedulerBudgetMode::FAST_RETURN,
        "high instability should force FAST_RETURN");
    expect_true(snapshot.reason == CustomScheduler::SchedulerBudgetReason::INSTABILITY,
        "high instability should use INSTABILITY reason");
    expect_true(snapshot.early_return, "unstable round should early return");
    expect_true(!snapshot.rebuild_ran, "unstable round should skip rebuild");
    expect_true(!snapshot.lazy_ran, "unstable round should skip lazy refine");
    expect_true(!snapshot.lns_ran, "Phase 5 should keep lns disabled");
}

void test_recent_reassignment_cooldown_skips_lazy_refinement()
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

    scheduler.initialize(1000);
    scheduler.my_scheduler.solver.update();

    env->system_timestep = 1;
    env->curr_task_schedule[0] = 0;
    env->curr_task_schedule[1] = -1;
    env->task_pool[0].agent_assigned = 0;
    scheduler.my_scheduler.solver.update();

    env->plan_start_time = std::chrono::steady_clock::now();
    const auto schedule = run_schedule(scheduler, 200);
    const auto snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(schedule.size() == 2, "cooldown round should still return a full-sized schedule");
    expect_true(snapshot.policy_applied, "budget policy should be applied");
    expect_true(snapshot.mode == CustomScheduler::SchedulerBudgetMode::FAST_RETURN,
        "active guardrail cooldown should force FAST_RETURN");
    expect_true(snapshot.reason == CustomScheduler::SchedulerBudgetReason::INSTABILITY,
        "cooldown-driven fast return should be reported as INSTABILITY");
    expect_true(snapshot.active_guardrail_cooldowns > 0,
        "snapshot should report active guardrail cooldowns");
    expect_true(snapshot.early_return, "cooldown round should early return");
    expect_true(!snapshot.lazy_ran, "cooldown round should skip lazy refinement");
    expect_true(!snapshot.lns_ran, "Phase 5 should keep lns disabled");
}

void test_stable_round_runs_lazy_refinement_when_budget_allows()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 1);

    env->curr_states[0] = State(0, 0, 0, env->max_counter);
    env->system_states[0] = env->curr_states[0];
    env->start_states[0] = env->curr_states[0];
    env->task_pool[0] = make_task(0, {1});

    scheduler.initialize(1000);
    env->plan_start_time = std::chrono::steady_clock::now();

    const auto schedule = run_schedule(scheduler, 200);
    const auto snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(schedule.size() == 1, "stable round should return a valid schedule vector");
    expect_true(snapshot.policy_applied, "budget policy should be applied");
    expect_true(snapshot.mode == CustomScheduler::SchedulerBudgetMode::REBUILD_AND_LAZY,
        "stable round with budget should run rebuild and lazy refinement");
    expect_true(snapshot.reason == CustomScheduler::SchedulerBudgetReason::NONE,
        "stable round should not report an instability or budget fault");
    expect_true(!snapshot.early_return, "stable round should not early return");
    expect_true(snapshot.rebuild_ran, "stable round should run rebuild");
    expect_true(snapshot.lazy_ran, "stable round should run lazy refine");
    expect_true(!snapshot.lns_ran, "Phase 5 should keep lns disabled");
}

void test_rebuild_only_round_skips_lazy_refinement()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 1);

    env->curr_states[0] = State(0, 0, 0, env->max_counter);
    env->system_states[0] = env->curr_states[0];
    env->start_states[0] = env->curr_states[0];
    env->task_pool[0] = make_task(0, {1});

    scheduler.initialize(1000);
    env->plan_start_time = std::chrono::steady_clock::now();

    const auto schedule = run_schedule(scheduler, 60, false);
    const auto snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(schedule.size() == 1, "rebuild-only round should return a valid schedule vector");
    expect_true(snapshot.policy_applied, "budget policy should be applied");
    expect_true(snapshot.mode == CustomScheduler::SchedulerBudgetMode::REBUILD_ONLY,
        "limited but sufficient budget should land in REBUILD_ONLY");
    expect_true(snapshot.reason == CustomScheduler::SchedulerBudgetReason::NONE,
        "rebuild-only round should not report instability or planner deadline");
    expect_true(!snapshot.early_return, "rebuild-only round should not early return");
    expect_true(snapshot.rebuild_ran, "rebuild-only round should still rebuild");
    expect_true(!snapshot.lazy_ran, "rebuild-only round should skip lazy refinement");
    expect_true(!snapshot.lns_ran, "Phase 5 should keep lns disabled");
}

void test_planner_deadline_forces_fast_return()
{
    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 1);

    env->curr_states[0] = State(0, 0, 0, env->max_counter);
    env->system_states[0] = env->curr_states[0];
    env->system_states[0].current_action = Action::FW;
    env->system_states[0].counter.count = 1;
    env->curr_states[0].current_action = Action::FW;
    env->curr_states[0].counter.count = 1;
    env->start_states[0] = env->curr_states[0];
    env->staged_actions[0] = {Action::FW};
    env->task_pool[0] = make_task(0, {1});

    scheduler.initialize(1000);
    const auto first_schedule = run_schedule(scheduler, 200);
    const auto first_snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(first_schedule.size() == 1, "precondition run should return a valid schedule vector");
    expect_true(first_snapshot.max_instability_score > 0.0,
        "precondition run should populate instability summary fields before short-circuit");

    env->plan_start_time = std::chrono::steady_clock::now() - std::chrono::milliseconds(100);

    const auto schedule = run_schedule(scheduler, 10, false);
    const auto snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(schedule.size() == 1, "planner deadline short-circuit should preserve schedule vector size");
    expect_true(snapshot.policy_applied, "budget policy should be recorded on planner deadline short-circuit");
    expect_true(snapshot.mode == CustomScheduler::SchedulerBudgetMode::FAST_RETURN,
        "planner deadline should force FAST_RETURN");
    expect_true(snapshot.reason == CustomScheduler::SchedulerBudgetReason::PLANNER_DEADLINE,
        "planner deadline short-circuit should report PLANNER_DEADLINE");
    expect_true(snapshot.early_return, "planner deadline should early return");
    expect_true(!snapshot.rebuild_ran, "planner deadline should skip rebuild");
    expect_true(!snapshot.lazy_ran, "planner deadline should skip lazy refinement");
    expect_true(!snapshot.lns_ran, "planner deadline should keep lns disabled");
    expect_true(snapshot.max_instability_score == 0.0,
        "planner deadline short-circuit should clear stale instability summary fields");
    expect_true(snapshot.max_prefix_pressure_score == 0.0,
        "planner deadline short-circuit should clear stale prefix-pressure summary fields");
    expect_true(snapshot.active_guardrail_cooldowns == 0,
        "planner deadline short-circuit should clear stale guardrail cooldown counts");
}

} // namespace

int main()
{
    try
    {
        test_unstable_feedback_skips_lazy_refinement();
        test_recent_reassignment_cooldown_skips_lazy_refinement();
        test_stable_round_runs_lazy_refinement_when_budget_allows();
        test_rebuild_only_round_skips_lazy_refinement();
        test_planner_deadline_forces_fast_return();
    }
    catch (const std::exception& error)
    {
        std::cerr << "task_scheduler_time_budget_policy test failed: " << error.what() << std::endl;
        return EXIT_FAILURE;
    }

    std::cout << "task_scheduler_time_budget_policy test passed" << std::endl;
    return EXIT_SUCCESS;
}
