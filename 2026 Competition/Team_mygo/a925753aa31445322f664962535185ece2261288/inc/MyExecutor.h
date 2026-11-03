#pragma once

#include "ActionModel.h"
#include "Plan.h"
#include "SharedEnv.h"

namespace MyExecutor {

void initialize(int preprocess_time_limit, SharedEnvironment *env);

vector<State> process_new_plan(int sync_time_limit, Plan &plan,
                               vector<vector<Action>> &staged_actions,
                               SharedEnvironment *env);

void next_command(int exec_time_limit,
                  std::vector<ExecutionCommand> &agent_command,
                  SharedEnvironment *env);

bool mcp(int agent_id, std::vector<ExecutionCommand> &agent_command,
         SharedEnvironment *env);

} // namespace MyExecutor
