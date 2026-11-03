#ifndef MY_PLANNER_EXECUTOR_H
#define MY_PLANNER_EXECUTOR_H

#include "SharedEnv.h"
#include "Plan.h"

namespace MyPlanner
{
    void execute_initialize(int preprocess_time_limit, SharedEnvironment* env);

    std::vector<State> execute_process_new_plan(
        int sync_time_limit, Plan& plan,
        std::vector<std::vector<Action>>& staged_actions,
        SharedEnvironment* env);

    void execute_next_command(int exec_time_limit,
                              std::vector<ExecutionCommand>& agent_command,
                              SharedEnvironment* env);

    bool mcp(int agent_id, std::vector<ExecutionCommand>& agent_command,
             SharedEnvironment* env);
}

#endif
