#pragma once
#include "IExecutorStrategy.h"
#include <list>

class BaselineTPG : public IExecutorStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    std::vector<State> process_new_plan(SharedEnvironment* env, Plan& plan,
                                         std::vector<std::vector<Action>>& staged_actions) override;
    void next_command(SharedEnvironment* env, int exec_time_limit,
                      std::vector<ExecutionCommand>& agent_command) override;

private:
    bool mcp(SharedEnvironment* env, int agent_id, std::vector<bool>& curr_decision,
             std::vector<ExecutionCommand>& agent_command);

    std::vector<std::list<int>> tpg;
    std::vector<int> previous_locations;
    std::vector<State> predicted_states;
    int window_size = 1;
};
