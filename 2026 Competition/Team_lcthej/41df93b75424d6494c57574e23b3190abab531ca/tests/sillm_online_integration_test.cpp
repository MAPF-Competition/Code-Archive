#include <cassert>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "lorr_online.h"
#include "online_config.h"

using namespace sillm;

namespace {

void setEnv(const char* key, const char* value)
{
    if (value) setenv(key, value, 1);
    else unsetenv(key);
}

Task makeTask(int id, std::initializer_list<int> locs, int revealed = 0)
{
    Task t;
    t.task_id = id;
    t.t_revealed = revealed;
    t.t_completed = -1;
    t.agent_assigned = -1;
    t.locations.assign(locs.begin(), locs.end());
    t.idx_next_loc = 0;
    return t;
}

SharedEnvironment makeEnv(int rows, int cols, std::vector<int> locs, std::vector<int> orientations)
{
    SharedEnvironment env;
    env.num_of_agents = static_cast<int>(locs.size());
    env.rows = rows;
    env.cols = cols;
    env.map.assign(rows * cols, 0);
    env.map_name = "toy";
    env.curr_timestep = 0;
    env.system_timestep = 0;
    env.min_planner_communication_time = 1000;
    env.action_time = 100;
    env.max_counter = 1;
    env.curr_states.resize(locs.size());
    env.system_states.resize(locs.size());
    env.goal_locations.resize(locs.size());
    env.curr_task_schedule.assign(locs.size(), -1);
    env.staged_actions.resize(locs.size());
    for (int i = 0; i < static_cast<int>(locs.size()); ++i)
    {
        State s(locs[i], 0, orientations[i], 1);
        env.curr_states[i] = s;
        env.system_states[i] = s;
    }
    env.plan_start_time = std::chrono::steady_clock::now();
    return env;
}

void testSchedulerValidityAndDuplicates()
{
    setEnv("LORR_SILLM_ENABLE", "1");
    setEnv("LORR_SILLM_REQUIRE_MODEL", "0");
    SharedEnvironment env = makeEnv(3, 3, {0, 8}, {0, 2});
    env.new_freeagents = {0, 1};
    env.task_pool[1] = makeTask(1, {1}, 0);
    env.task_pool[2] = makeTask(2, {2}, 10);       // unrevealed
    env.task_pool[3] = makeTask(3, {3}, 0); env.task_pool[3].agent_assigned = 0;
    env.task_pool[4] = makeTask(4, {4}, 0); env.task_pool[4].t_completed = 0;
    env.task_pool[5] = makeTask(5, {5, 6}, 0); env.task_pool[5].idx_next_loc = 1;
    std::vector<int> prefix(env.num_of_agents, -1);
    assert(isValidNewTaskForSchedule(env, 1, prefix));
    assert(!isValidNewTaskForSchedule(env, 2, prefix));
    assert(!isValidNewTaskForSchedule(env, 3, prefix));
    assert(!isValidNewTaskForSchedule(env, 4, prefix));
    assert(!isValidNewTaskForSchedule(env, 5, prefix));
    prefix[0] = 1;
    assert(!isValidNewTaskForSchedule(env, 1, prefix));

    std::vector<int> schedule;
    assert(onlineSchedule(&env, 1000, schedule));
    int count_task1 = 0;
    for (int tid : schedule) if (tid == 1) count_task1++;
    assert(count_task1 == 1);
}

void testGuidanceCostPreference()
{
    setEnv("LORR_SILLM_ENABLE", "1");
    SharedEnvironment env = makeEnv(3, 3, {0}, {0});
    env.new_freeagents = {0};
    env.task_pool[10] = makeTask(10, {1}, 0);
    env.task_pool[20] = makeTask(20, {8}, 0);
    const double near_cost = guidanceTaskCostForTest(env, 0, 10, GuidanceMode::BackwardDijkstra);
    const double far_cost = guidanceTaskCostForTest(env, 0, 20, GuidanceMode::BackwardDijkstra);
    assert(near_cost < far_cost);
    std::vector<int> schedule;
    assert(onlineSchedule(&env, 1000, schedule));
    assert(schedule.size() == 1 && schedule[0] == 10);
}

void testPlannerModelFallbackAndCounterGating()
{
    setEnv("LORR_SILLM_ENABLE", "1");
    setEnv("LORR_SILLM_REQUIRE_MODEL", "0");
    setEnv("LORR_SILLM_MODEL_PATH", nullptr);
    SharedEnvironment env = makeEnv(1, 3, {0}, {0});
    env.goal_locations[0].push_back({1, 0});
    env.system_states[0].counter.count = 1;
    env.system_states[0].counter.maxCount = 3;
    env.system_states[0].current_action = Action::CR;
    onlinePlannerInitialize(&env, 1000);
    Plan plan;
    assert(onlinePlan(&env, 1000, plan));
    assert(plan.actions.size() == 1);
    assert(plan.actions[0][0] == Action::W);

    env.system_states[0].counter.count = 0;
    env.system_states[0].current_action = Action::NA;
    Plan plan2;
    assert(onlinePlan(&env, 1000, plan2));
    assert(plan2.actions.size() == 1);
}

void testRequiredModelMissingAndChecksumMismatch()
{
    setEnv("LORR_SILLM_ENABLE", "1");
    setEnv("LORR_SILLM_REQUIRE_MODEL", "1");
    setEnv("LORR_SILLM_MODEL_PATH", "definitely_missing_model.pt");
    setEnv("LORR_SILLM_MODEL_SHA256", nullptr);
    SharedEnvironment env = makeEnv(1, 2, {0}, {0});
    bool threw = false;
    try { onlinePlannerInitialize(&env, 1000); }
    catch (const std::exception&) { threw = true; }
    assert(threw);

    setEnv("LORR_SILLM_REQUIRE_MODEL", "0");
    setEnv("LORR_SILLM_MODEL_PATH", nullptr);
    const std::string empty_hash = sha256FileHex("/dev/null");
    assert(empty_hash == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
}

void testExecutorDelayStopDependencyStopSafeGoAndSwap()
{
    setEnv("LORR_SILLM_ENABLE", "1");

    // Safe forward into an empty cell.
    SharedEnvironment env = makeEnv(1, 3, {0, 2}, {0, 2});
    onlineExecutorInitialize(&env, 1000);
    Plan plan;
    plan.actions = {{Action::FW}, {Action::W}};
    std::vector<std::vector<Action>> staged(2);
    std::vector<State> predicted;
    assert(onlineProcessNewPlan(&env, 1000, plan, staged, predicted));
    env.staged_actions = staged;
    std::vector<ExecutionCommand> commands;
    assert(onlineNextCommand(&env, 100, commands));
    assert(commands[0] == ExecutionCommand::GO);

    // Occupied target dependency blocks GO.
    SharedEnvironment blocked = makeEnv(1, 3, {0, 1}, {0, 0});
    onlineExecutorInitialize(&blocked, 1000);
    Plan blocked_plan;
    blocked_plan.actions = {{Action::FW}, {Action::W}};
    std::vector<std::vector<Action>> blocked_staged(2);
    assert(onlineProcessNewPlan(&blocked, 1000, blocked_plan, blocked_staged, predicted));
    blocked.staged_actions = blocked_staged;
    assert(onlineNextCommand(&blocked, 100, commands));
    assert(commands[0] == ExecutionCommand::STOP);

    // Forced delay blocks even a dependency-satisfied action.
    SharedEnvironment delayed = makeEnv(1, 3, {0}, {0});
    delayed.system_states[0].delay.inDelay = true;
    onlineExecutorInitialize(&delayed, 1000);
    Plan delayed_plan;
    delayed_plan.actions = {{Action::FW}};
    std::vector<std::vector<Action>> delayed_staged(1);
    assert(onlineProcessNewPlan(&delayed, 1000, delayed_plan, delayed_staged, predicted));
    delayed.staged_actions = delayed_staged;
    assert(onlineNextCommand(&delayed, 100, commands));
    assert(commands[0] == ExecutionCommand::STOP);

    // Two-agent edge swap/crossing is dependency-blocked.
    SharedEnvironment swap = makeEnv(1, 2, {0, 1}, {0, 2});
    onlineExecutorInitialize(&swap, 1000);
    Plan swap_plan;
    swap_plan.actions = {{Action::FW}, {Action::FW}};
    std::vector<std::vector<Action>> swap_staged(2);
    assert(onlineProcessNewPlan(&swap, 1000, swap_plan, swap_staged, predicted));
    swap.staged_actions = swap_staged;
    assert(onlineNextCommand(&swap, 100, commands));
    assert(commands[0] == ExecutionCommand::STOP);
    assert(commands[1] == ExecutionCommand::STOP);
}

void testPythonBridgeNotRequiredForOnlineMode()
{
    setEnv("LORR_SILLM_ENABLE", "1");
    setEnv("LORR_SILLM_REQUIRE_MODEL", "0");
    SharedEnvironment env = makeEnv(1, 2, {0}, {0});
    env.goal_locations[0].push_back({1, 0});
    // This calls only C++ online integration and must not inspect or require Python bridge flags.
    onlinePlannerInitialize(&env, 1000);
    Plan plan;
    assert(onlinePlan(&env, 1000, plan));
    assert(plan.actions.size() == 1);
}

} // namespace

int main()
{
    testSchedulerValidityAndDuplicates();
    testGuidanceCostPreference();
    testPlannerModelFallbackAndCounterGating();
    testRequiredModelMissingAndChecksumMismatch();
    testExecutorDelayStopDependencyStopSafeGoAndSwap();
    testPythonBridgeNotRequiredForOnlineMode();
    std::cout << "sillm_online_integration_test passed\n";
    return 0;
}
