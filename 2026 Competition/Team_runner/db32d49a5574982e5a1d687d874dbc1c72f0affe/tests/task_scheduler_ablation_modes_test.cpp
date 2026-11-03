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

class AblationModeGuard {
public:
    explicit AblationModeGuard(const char* value)
    {
        const char* current = std::getenv(CustomScheduler::ABLATION_MODE_ENV_VAR);
        if (current != nullptr)
        {
            had_previous_ = true;
            previous_value_ = current;
        }
        set(value);
    }

    ~AblationModeGuard()
    {
        if (had_previous_)
        {
            set(previous_value_.c_str());
        }
        else
        {
            unsetenv(CustomScheduler::ABLATION_MODE_ENV_VAR);
        }
    }

private:
    void set(const char* value)
    {
        if (value == nullptr)
        {
            unsetenv(CustomScheduler::ABLATION_MODE_ENV_VAR);
            return;
        }
        setenv(CustomScheduler::ABLATION_MODE_ENV_VAR, value, 1);
    }

    bool had_previous_ = false;
    std::string previous_value_;
};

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

std::vector<int> run_schedule(TaskScheduler& scheduler, int time_limit = 200)
{
    CustomScheduler::get_scheduler_type() = CustomScheduler::SchedulerType::GREEDY;
    scheduler.env->plan_start_time = std::chrono::steady_clock::now();
    scheduler.initialize(1000);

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

void test_default_mode_is_full_stack()
{
    AblationModeGuard guard(nullptr);

    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 1);

    env->curr_states[0] = State(0, 0, 0, env->max_counter);
    env->system_states[0] = env->curr_states[0];
    env->start_states[0] = env->curr_states[0];
    env->task_pool[0] = make_task(0, {1});

    const auto schedule = run_schedule(scheduler);
    const auto snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(schedule.size() == 1, "default mode should return a valid schedule");
    expect_true(
        scheduler.my_scheduler.get_current_ablation_mode() == CustomScheduler::AblationMode::FULL_STACK,
        "default ablation mode should be FULL_STACK");
    expect_true(snapshot.policy_applied, "FULL_STACK mode should still apply budget policy");
}

void test_baseline_mode_disables_budget_policy_layers()
{
    AblationModeGuard guard("baseline");

    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 2);

    env->curr_states[0] = State(8, 0, 2, env->max_counter);
    env->curr_states[1] = State(0, 0, 0, env->max_counter);
    env->system_states = env->curr_states;
    env->start_states = env->curr_states;
    env->curr_task_schedule[0] = 0;

    env->task_pool[0] = make_task(0, {1, 2});
    env->task_pool[0].agent_assigned = 0;
    env->task_pool[0].idx_next_loc = 0;

    const auto schedule = run_schedule(scheduler);
    const auto snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(
        scheduler.my_scheduler.get_current_ablation_mode() == CustomScheduler::AblationMode::BASELINE,
        "baseline env var should select BASELINE mode");
    expect_true(!snapshot.policy_applied, "BASELINE mode should bypass Phase 5 budget policy");
    expect_true(schedule[0] == 0, "BASELINE mode should keep unopened incumbent pinned");
}

void test_costing_only_mode_keeps_surcharge_without_guardrail_or_budget()
{
    AblationModeGuard guard("costing_only");

    TaskScheduler scheduler(new SharedEnvironment());
    SharedEnvironment* env = scheduler.env;
    initialise_env(env, 3, 3, 2);

    env->curr_states[0] = State(0, 0, 0, env->max_counter);
    env->curr_states[1] = State(0, 0, 0, env->max_counter);
    env->system_states = env->curr_states;
    env->start_states = env->curr_states;
    env->task_pool[0] = make_task(0, {1});

    scheduler.initialize(1000);
    scheduler.my_scheduler.solver.update();

    env->system_timestep = 1;
    env->system_states[0].delay.inDelay = true;
    scheduler.my_scheduler.solver.update();

    const uint64_t delayed_cost = scheduler.my_scheduler.solver.get_dist(0, 0);
    const uint64_t stable_cost = scheduler.my_scheduler.solver.get_dist(1, 0);
    const auto schedule = run_schedule(scheduler);
    const auto snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(
        scheduler.my_scheduler.get_current_ablation_mode() == CustomScheduler::AblationMode::COSTING_ONLY,
        "costing_only env var should select COSTING_ONLY mode");
    expect_true(delayed_cost > stable_cost, "COSTING_ONLY mode should keep disturbance surcharge active");
    expect_true(!snapshot.policy_applied, "COSTING_ONLY mode should bypass Phase 5 budget policy");
    expect_true(schedule.size() == 2, "COSTING_ONLY mode should still produce a full schedule");
}

void test_costing_and_guardrails_mode_disables_only_phase5_budget_policy()
{
    AblationModeGuard guard("costing_and_guardrails");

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

    const auto guardrail = scheduler.my_scheduler.solver.get_reassignment_guardrail_snapshot(0);
    const auto schedule = run_schedule(scheduler);
    const auto snapshot = scheduler.my_scheduler.get_budget_snapshot();

    expect_true(
        scheduler.my_scheduler.get_current_ablation_mode() ==
            CustomScheduler::AblationMode::COSTING_AND_GUARDRAILS,
        "costing_and_guardrails env var should select COSTING_AND_GUARDRAILS mode");
    expect_true(guardrail.cooldown_ticks > 0, "guardrail cooldown should still be armed before planning");
    expect_true(schedule[0] == 0, "COSTING_AND_GUARDRAILS mode should keep Phase 4 ping-pong guardrail");
    expect_true(!snapshot.policy_applied, "COSTING_AND_GUARDRAILS mode should disable only Phase 5 budget policy");
}

} // namespace

int main()
{
    try
    {
        test_default_mode_is_full_stack();
        test_baseline_mode_disables_budget_policy_layers();
        test_costing_only_mode_keeps_surcharge_without_guardrail_or_budget();
        test_costing_and_guardrails_mode_disables_only_phase5_budget_policy();
    }
    catch (const std::exception& error)
    {
        std::cerr << "task_scheduler_ablation_modes test failed: " << error.what() << std::endl;
        return EXIT_FAILURE;
    }

    std::cout << "task_scheduler_ablation_modes test passed" << std::endl;
    return EXIT_SUCCESS;
}
