#pragma once

#include "Executor.h"

namespace CombinedTrackExecutor {

void initialize(Executor& executor, int preprocess_time_limit);
vector<State> process_new_plan(
    Executor& executor,
    int sync_time_limit,
    Plan& plan,
    vector<vector<Action>>& staged_actions);
void next_command(
    Executor& executor,
    int exec_time_limit,
    std::vector<ExecutionCommand>& agent_command);
bool mcp(
    Executor& executor,
    int agent_id,
    vector<bool>& curr_decision,
    std::vector<ExecutionCommand>& agent_command);

} // namespace CombinedTrackExecutor
