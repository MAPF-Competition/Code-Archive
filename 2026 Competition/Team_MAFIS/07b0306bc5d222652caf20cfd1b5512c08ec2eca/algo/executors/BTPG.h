#pragma once
#include "IExecutorStrategy.h"
#include <list>
#include <vector>
#include <unordered_set>

// Bidirectional TPG Executor (E2)
// Instead of rigid visit ordering, allows first-come-first-served resolution.
// When agent A wants to move to cell C occupied by B:
//   - If B is also moving away (FW action), both can GO (swap/follow resolution)
//   - If B is stationary/rotating, A must wait only if B hasn't committed to leaving
// Proven 8-20% improvement over rigid TPG (AAAI 2024)

class BTPG : public IExecutorStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    std::vector<State> process_new_plan(SharedEnvironment* env, Plan& plan,
                                         std::vector<std::vector<Action>>& staged_actions) override;
    void next_command(SharedEnvironment* env, int exec_time_limit,
                      std::vector<ExecutionCommand>& agent_command) override;

private:
    // Per-cell: which agents are currently at or committed to this cell
    // Unlike rigid TPG, we don't enforce ordering — we check actual state
    std::vector<int> cell_occupant;        // cell -> agent currently there (-1 if empty)
    std::vector<int> cell_incoming;        // cell -> agent moving toward it (-1 if none)
    std::vector<State> predicted_states;
    int window_size = 1;

    // Resolve GO/STOP for a single agent, considering neighbors
    enum ResolveState { UNRESOLVED, RESOLVING, RESOLVED };
    bool resolve_agent(SharedEnvironment* env, int agent_id,
                       std::vector<ResolveState>& state,
                       std::vector<ExecutionCommand>& commands,
                       int depth);
};
