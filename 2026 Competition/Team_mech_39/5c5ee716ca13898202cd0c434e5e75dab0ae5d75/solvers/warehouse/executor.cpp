#include "warehouse/executor.hpp"

#include "default_executor.h"

namespace warehouse {

void execute_initialize(int preprocess_time_limit, SharedEnvironment* env) {
    DefaultPlanner::execute_initialize(preprocess_time_limit, env);
}

std::vector<State> execute_process_new_plan(int sync_time_limit, Plan& plan,
                                            std::vector<std::vector<Action>>& staged_actions,
                                            SharedEnvironment* env) {
    return DefaultPlanner::execute_process_new_plan(sync_time_limit, plan, staged_actions, env);
}

void execute_next_command(int exec_time_limit, std::vector<ExecutionCommand>& agent_command,
                          SharedEnvironment* env) {
    DefaultPlanner::execute_next_command(exec_time_limit, agent_command, env);
}

}
