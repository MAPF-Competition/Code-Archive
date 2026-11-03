#include <cassert>
#include <iostream>
#include <vector>

#include "SotaContext.h"

namespace
{

SharedEnvironment make_line_env()
{
    SharedEnvironment env;
    env.rows = 2;
    env.cols = 5;
    env.map_name = "maze-unit-test.map";
    env.map.assign(env.rows * env.cols, 1);
    for (int c = 0; c < env.cols; c++) env.map[c] = 0;
    env.map[env.cols + 4] = 0; // disconnected reachable-free island for sentinel tests.
    env.num_of_agents = 2;
    env.curr_timestep = 10;
    env.system_states = {State(0, 10, 0), State(4, 10, 2)};
    env.curr_states = env.system_states;
    env.staged_actions.resize(env.num_of_agents);
    Task open_task;
    open_task.task_id = 7;
    open_task.t_revealed = 1;
    open_task.locations = {4};
    env.task_pool[7] = open_task;
    return env;
}

} // namespace

int main()
{
    SharedEnvironment env = make_line_env();
    auto context = sota::SotaContext::for_environment(&env);
    assert(context->initialize(&env, 1000));
    assert(context->ready());
    assert(context->learned_control_is_advisory_only());

    const auto& graph = context->graph_summary();
    assert(graph.rows == 2);
    assert(graph.cols == 5);
    assert(graph.passable_cells == 6);
    assert(graph.connected_components == 2);
    assert(graph.articulation_points >= 1);
    assert(graph.bridges >= 1);
    assert(graph.corridors >= 1);
    assert(context->distance(0, 4) == 4);
    assert(context->distance(0, 9) == sota::kUnreachableDistance);
    assert(context->distance(-1, 4) == sota::kUnreachableDistance);
    assert(context->degree(2) == 2);
    assert(context->component_id(0) != context->component_id(9));
    assert(context->corridor_id(2) >= 0);
    assert(context->bottleneck(2).capacity >= 1);

    sota::AdvisoryRanking ranking;
    ranking.agent_id = 0;
    ranking.location = 0;
    ranking.timestep = 10;
    ranking.confidence = 1.2;
    ranking.source = "unit";
    ranking.action_ranking = {Action::NA, Action::FW, Action::FW, Action::CR};
    assert(context->advisory_bus().submit_action_ranking(ranking));
    auto rankings = context->advisory_bus().snapshot_rankings();
    assert(rankings.size() == 1);
    assert(rankings[0].action_ranking.size() == 4);
    assert(rankings[0].confidence == 1.0);
    assert(!context->advisory_bus().can_issue_direct_control());

    std::vector<int> proposed = {7, 7};
    context->telemetry().record_schedule_validation(&env, proposed);
    std::vector<ExecutionCommand> commands = {ExecutionCommand::GO, ExecutionCommand::STOP};
    context->telemetry().record_stop_commands(&env, commands);
    context->update_dynamic_state(&env);
    const std::string telemetry = context->telemetry().to_json_string();
    assert(telemetry.find("invalid_schedule_count") != std::string::npos);
    assert(telemetry.find("stop_ratio") != std::string::npos);

    std::cout << "sota_context test passed" << std::endl;
    return 0;
}
