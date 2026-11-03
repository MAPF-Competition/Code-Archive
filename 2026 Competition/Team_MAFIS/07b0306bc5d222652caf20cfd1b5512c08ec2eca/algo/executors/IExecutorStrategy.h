#pragma once
#include "SharedEnv.h"
#include "Plan.h"
#include "ActionModel.h"
#include <vector>

class IExecutorStrategy {
public:
    virtual ~IExecutorStrategy() = default;
    virtual void initialize(SharedEnvironment* env, int preprocess_time_limit) = 0;
    virtual std::vector<State> process_new_plan(SharedEnvironment* env, Plan& plan,
                                                 std::vector<std::vector<Action>>& staged_actions) = 0;
    virtual void next_command(SharedEnvironment* env, int exec_time_limit,
                              std::vector<ExecutionCommand>& agent_command) = 0;
};
