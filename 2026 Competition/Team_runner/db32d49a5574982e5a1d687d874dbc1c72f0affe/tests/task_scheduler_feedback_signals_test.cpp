#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>

#include "TaskScheduler.h"
#include "custom_scheduler/scheduler_solver.h"

namespace {

constexpr double kEpsilon = 1e-9;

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

void test_recent_stop_score_updates()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 1);

    env.system_states[0] = State(0, 0, 0, env.max_counter);
    env.system_states[0].current_action = Action::FW;
    env.system_states[0].counter.count = 1;
    env.curr_states[0] = env.system_states[0];
    env.start_states[0] = env.system_states[0];
    env.staged_actions[0] = {Action::FW};

    CustomScheduler::SchedulerSolver solver(&env);
    solver.update();
    const auto initial = solver.get_feedback_snapshot(0);
    assert(std::abs(initial.recent_stop_score) < kEpsilon);

    env.system_timestep = 1;
    solver.update();
    const auto stalled = solver.get_feedback_snapshot(0);
    assert(stalled.recent_stop_score > initial.recent_stop_score);

    env.system_timestep = 2;
    env.system_states[0].counter.count = 2;
    solver.update();
    const auto progressed = solver.get_feedback_snapshot(0);
    assert(progressed.recent_stop_score < stalled.recent_stop_score);
}

void test_delay_score_updates()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 1);

    env.system_states[0] = State(0, 0, 0, env.max_counter);
    env.curr_states[0] = env.system_states[0];
    env.start_states[0] = env.system_states[0];

    CustomScheduler::SchedulerSolver solver(&env);
    solver.update();
    const auto initial = solver.get_feedback_snapshot(0);
    assert(std::abs(initial.delay_score) < kEpsilon);

    env.system_timestep = 1;
    env.system_states[0].delay.inDelay = true;
    solver.update();
    const auto delayed = solver.get_feedback_snapshot(0);
    assert(delayed.delay_score > initial.delay_score);

    env.system_timestep = 2;
    env.system_states[0].delay.inDelay = false;
    solver.update();
    const auto recovered = solver.get_feedback_snapshot(0);
    assert(recovered.delay_score < delayed.delay_score);
}

void test_prefix_pressure_score_tracks_front_action_progress()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 1);

    env.system_states[0] = State(0, 0, 0, env.max_counter);
    env.system_states[0].current_action = Action::FW;
    env.system_states[0].counter.count = 2;
    env.curr_states[0] = env.system_states[0];
    env.start_states[0] = env.system_states[0];
    env.staged_actions[0] = {Action::FW, Action::W};

    CustomScheduler::SchedulerSolver solver(&env);
    solver.update();
    const auto initial = solver.get_feedback_snapshot(0);
    assert(initial.prefix_pressure_score > 0.0);

    env.system_timestep = 1;
    env.system_states[0].counter.count = 4;
    solver.update();
    const auto progressed = solver.get_feedback_snapshot(0);
    assert(progressed.prefix_pressure_score < initial.prefix_pressure_score);
}

void test_blockage_proxy_changes_monotonically_with_signals()
{
    SharedEnvironment env;
    initialise_env(&env, 3, 3, 1);

    env.system_states[0] = State(0, 0, 0, env.max_counter);
    env.curr_states[0] = env.system_states[0];
    env.start_states[0] = env.system_states[0];

    CustomScheduler::SchedulerSolver solver(&env);
    solver.update();
    const auto baseline = solver.get_feedback_snapshot(0);
    assert(std::abs(baseline.blockage_proxy) < kEpsilon);

    env.system_timestep = 1;
    env.system_states[0].current_action = Action::FW;
    env.system_states[0].counter.count = 1;
    env.staged_actions[0] = {Action::FW};
    solver.update();
    const auto prefixed = solver.get_feedback_snapshot(0);
    assert(prefixed.blockage_proxy > baseline.blockage_proxy);

    env.system_timestep = 2;
    env.system_states[0].delay.inDelay = true;
    solver.update();
    const auto delayed = solver.get_feedback_snapshot(0);
    assert(delayed.blockage_proxy > prefixed.blockage_proxy);
}

} // namespace

int main()
{
    test_recent_stop_score_updates();
    test_delay_score_updates();
    test_prefix_pressure_score_tracks_front_action_progress();
    test_blockage_proxy_changes_monotonically_with_signals();

    std::cout << "task_scheduler_feedback_signals test passed" << std::endl;
    return 0;
}
