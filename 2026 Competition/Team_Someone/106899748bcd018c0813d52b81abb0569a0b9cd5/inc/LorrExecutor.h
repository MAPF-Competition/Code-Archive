#pragma once

#include "SharedEnv.h"
#include "Plan.h"
#include <vector>

namespace LORR {

void executor_initialize(int preprocess_time_limit, SharedEnvironment* env);
std::vector<State> executor_process_new_plan(int sync_time_limit,
                                             Plan& plan,
                                             std::vector<std::vector<Action>>& staged_actions,
                                             SharedEnvironment* env);
void executor_next_command(int exec_time_limit,
                           std::vector<ExecutionCommand>& agent_command,
                           SharedEnvironment* env);

} // namespace LORR
