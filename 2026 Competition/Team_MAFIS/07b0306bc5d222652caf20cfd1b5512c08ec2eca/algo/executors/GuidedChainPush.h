#pragma once
#include "IExecutorStrategy.h"
#include "common/GuidanceGraph.h"
#include "common/OccupancyMap.h"
#include <vector>

// Guided ChainPush Executor (E6) — NOVEL COMBINATION
// Combines ChainPush MCP with guidance graph awareness:
// - Uses chain-push for GO/STOP resolution (like E3)
// - Additionally prioritizes agents moving along guidance direction
// - Agents moving AGAINST guidance get lower priority in conflict resolution
// - This enforces one-way traffic patterns even though the planner may not know about them

class GuidedChainPush : public IExecutorStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    std::vector<State> process_new_plan(SharedEnvironment* env, Plan& plan,
                                         std::vector<std::vector<Action>>& staged_actions) override;
    void next_command(SharedEnvironment* env, int exec_time_limit,
                      std::vector<ExecutionCommand>& agent_command) override;

    void set_guidance(const GuidanceGraph* g) { guidance = g; }

private:
    std::vector<State> predicted_states;
    const GuidanceGraph* guidance = nullptr;
    OccupancyMap occ;

    enum ResolveState { UNRESOLVED, RESOLVING, GO_RESOLVED, STOP_RESOLVED };

    bool resolve_agent(SharedEnvironment* env, int agent_id,
                       std::vector<ResolveState>& rstate,
                       std::vector<ExecutionCommand>& commands,
                       int depth);

    // Check if agent's next action follows guidance direction
    bool follows_guidance(SharedEnvironment* env, int agent_id);
};
