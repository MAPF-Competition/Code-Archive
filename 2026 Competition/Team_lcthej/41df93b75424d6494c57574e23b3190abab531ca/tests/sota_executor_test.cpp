#include <cassert>
#include <chrono>
#include <iostream>
#include <vector>

#include "SotaExecutor.h"

namespace {

SharedEnvironment make_env(int rows, int cols, int agents, const std::string& name)
{
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.num_of_agents = agents;
    env.map_name = name;
    env.map.assign(rows * cols, 0);
    env.curr_timestep = 0;
    env.system_timestep = 0;
    env.max_counter = 4;
    env.action_time = 100;
    env.min_planner_communication_time = 800;
    env.curr_states.resize(agents);
    env.system_states.resize(agents);
    env.start_states.resize(agents);
    env.staged_actions.resize(agents);
    env.curr_task_schedule.assign(agents, -1);
    for (int a = 0; a < agents; ++a) {
        env.system_states[a] = State(a % std::max(1, rows * cols), 0, 0, env.max_counter);
        env.curr_states[a] = env.system_states[a];
        env.start_states[a] = env.system_states[a];
    }
    return env;
}

sota::SotaExecutor init(SharedEnvironment& env)
{
    sota::SotaExecutor executor;
    assert(executor.initialize(1000, &env));
    return executor;
}

int go_count(const std::vector<ExecutionCommand>& commands)
{
    int count = 0;
    for (ExecutionCommand c : commands) if (c == ExecutionCommand::GO) ++count;
    return count;
}


void test_non_conflicting_agents_progress()
{
    SharedEnvironment env = make_env(2, 5, 2, "random-executor-progress.map");
    env.system_states[0] = State(0, 0, 0, env.max_counter);
    env.system_states[1] = State(5, 0, 0, env.max_counter);
    env.curr_states = env.system_states;
    env.staged_actions[0] = {Action::FW};
    env.staged_actions[1] = {Action::FW};
    auto executor = init(env);
    std::vector<ExecutionCommand> commands;
    assert(executor.next_command(50, commands, &env));
    assert(go_count(commands) == 2);
}

void test_one_lane_corridor_opposing_tokens()
{
    SharedEnvironment env = make_env(1, 5, 2, "maze-executor-corridor.map");
    env.system_states[0] = State(0, 0, 0, env.max_counter);
    env.system_states[1] = State(4, 0, 2, env.max_counter);
    env.curr_states = env.system_states;
    env.staged_actions[0] = {Action::FW};
    env.staged_actions[1] = {Action::FW};
    auto executor = init(env);
    std::vector<ExecutionCommand> commands;
    assert(executor.next_command(50, commands, &env));
    assert(commands.size() == 2);
    assert(go_count(commands) == 1);
    assert(executor.last_run_summary(&env).corridor_token_waits >= 1);
}

void test_intersection_metering()
{
    SharedEnvironment env = make_env(3, 3, 3, "room-executor-intersection.map");
    env.map.assign(9, 1);
    env.map[1] = env.map[3] = env.map[4] = env.map[5] = env.map[7] = 0;
    env.system_states[0] = State(3, 0, 0, env.max_counter); // west of center, eastbound
    env.system_states[1] = State(5, 0, 2, env.max_counter); // east of center, westbound
    env.system_states[2] = State(1, 0, 1, env.max_counter); // north of center, southbound
    env.curr_states = env.system_states;
    env.staged_actions[0] = {Action::FW};
    env.staged_actions[1] = {Action::FW};
    env.staged_actions[2] = {Action::FW};
    auto executor = init(env);
    std::vector<ExecutionCommand> commands;
    assert(executor.next_command(50, commands, &env));
    assert(go_count(commands) == 1);
}

void test_forced_delay_blocks_follower()
{
    SharedEnvironment env = make_env(1, 3, 2, "maze-executor-delay.map");
    env.system_states[0] = State(0, 0, 0, env.max_counter);
    env.system_states[1] = State(1, 0, 0, env.max_counter);
    env.system_states[1].delay.inDelay = true;
    env.curr_states = env.system_states;
    env.staged_actions[0] = {Action::FW};
    env.staged_actions[1] = {Action::FW};
    auto executor = init(env);
    std::vector<ExecutionCommand> commands;
    assert(executor.next_command(50, commands, &env));
    assert(commands[0] == ExecutionCommand::STOP);
    assert(commands[1] == ExecutionCommand::STOP);
}

void test_mid_action_clearing_priority()
{
    SharedEnvironment env = make_env(1, 3, 1, "random-executor-mid-action.map");
    env.system_states[0] = State(0, 0, 0, env.max_counter);
    env.system_states[0].counter.count = 1;
    env.system_states[0].current_action = Action::FW;
    env.curr_states = env.system_states;
    env.staged_actions[0] = {Action::FW};
    auto executor = init(env);
    std::vector<ExecutionCommand> commands;
    assert(executor.next_command(50, commands, &env));
    assert(commands[0] == ExecutionCommand::GO);
    assert(executor.last_run_summary(&env).mid_action_go == 1);
}

void test_stale_plan_trims_invalid_forward()
{
    SharedEnvironment env = make_env(1, 3, 1, "random-executor-stale.map");
    env.system_states[0] = State(2, 0, 0, env.max_counter);
    env.curr_states = env.system_states;
    std::vector<std::vector<Action>> staged(1);
    staged[0] = {Action::FW, Action::CR};
    Plan plan;
    plan.actions.resize(1);
    auto executor = init(env);
    std::vector<State> predicted;
    assert(executor.process_new_plan(50, plan, staged, predicted, &env));
    assert(staged[0].empty());
    assert(predicted.size() == 1);
    auto context = sota::SotaContext::for_environment(&env);
    assert(context->telemetry().to_json_string().find("stale_plan_events") != std::string::npos);
}

void test_stagnation_recovery_keeps_safe_release()
{
    SharedEnvironment env = make_env(1, 5, 2, "maze-executor-stagnation.map");
    env.system_states[0] = State(0, 0, 0, env.max_counter);
    env.system_states[1] = State(4, 0, 2, env.max_counter);
    env.curr_states = env.system_states;
    env.staged_actions[0] = {Action::FW};
    env.staged_actions[1] = {Action::FW};
    auto executor = init(env);
    std::vector<ExecutionCommand> commands;
    for (int t = 0; t < 12; ++t) {
        env.system_timestep = t;
        assert(executor.next_command(50, commands, &env));
    }
    assert(go_count(commands) == 1);
}

void test_large_n_complexity_smoke()
{
    const int agents = 2000;
    SharedEnvironment env = make_env(40, 50, agents, "random-executor-large.map");
    for (int a = 0; a < agents; ++a) {
        env.system_states[a] = State(a, 0, a % 4, env.max_counter);
        env.curr_states[a] = env.system_states[a];
    }
    auto executor = init(env);
    std::vector<ExecutionCommand> commands;
    auto start = std::chrono::steady_clock::now();
    assert(executor.next_command(50, commands, &env));
    auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count();
    assert(commands.size() == static_cast<size_t>(agents));
    assert(elapsed_ms < 500);
}

} // namespace

int main()
{
    test_non_conflicting_agents_progress();
    test_one_lane_corridor_opposing_tokens();
    test_intersection_metering();
    test_forced_delay_blocks_follower();
    test_mid_action_clearing_priority();
    test_stale_plan_trims_invalid_forward();
    test_stagnation_recovery_keeps_safe_release();
    test_large_n_complexity_smoke();
    std::cout << "sota_executor test passed" << std::endl;
    return 0;
}
