#pragma once
#include "IExecutorStrategy.h"
#include "common/OccupancyMap.h"
#include <vector>

// Chain-Push MCP Executor (E3)
// Like BTPG but with aggressive chain-following:
// When A→B→C are all trying to move forward in sequence,
// resolve the entire chain and issue GO to all if the chain terminates at a free cell.
// Uses DFS with VISITING/DONE markers for cycle detection.

class ChainPushMCP : public IExecutorStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    std::vector<State> process_new_plan(SharedEnvironment* env, Plan& plan,
                                         std::vector<std::vector<Action>>& staged_actions) override;
    void next_command(SharedEnvironment* env, int exec_time_limit,
                      std::vector<ExecutionCommand>& agent_command) override;

private:
    std::vector<State> predicted_states;
    int window_size = 1;
    OccupancyMap occ;

    enum ResolveState { UNRESOLVED, RESOLVING, GO_RESOLVED, STOP_RESOLVED };

    bool resolve_agent(SharedEnvironment* env, int agent_id,
                       std::vector<ResolveState>& rstate,
                       std::vector<ExecutionCommand>& commands,
                       int depth);
};
