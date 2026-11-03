#pragma once
#include "IExecutorStrategy.h"
#include "common/OccupancyMap.h"
#include <vector>

// PredictiveGO Executor (E4) — NOVEL: "Branch Prediction for MAPF"
// Uses delay statistics and configuration parameters to make probabilistic
// GO/STOP decisions. Instead of binary safe/unsafe, estimates the probability
// that a blocking agent will clear in time and issues speculative GO.
// Safety: ActionModel forces Wait on actual collision, so speculation is always safe.

class PredictiveGO : public IExecutorStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    std::vector<State> process_new_plan(SharedEnvironment* env, Plan& plan,
                                         std::vector<std::vector<Action>>& staged_actions) override;
    void next_command(SharedEnvironment* env, int exec_time_limit,
                      std::vector<ExecutionCommand>& agent_command) override;

private:
    std::vector<State> predicted_states;
    int window_size = 1;

    // Delay tracking per agent
    std::vector<int> delay_count;          // How many times this agent was delayed
    std::vector<int> total_delay_ticks;    // Total ticks spent delayed
    std::vector<bool> was_delayed_last;    // Was agent in delay last tick?
    std::vector<int> current_delay_start;  // Tick when current delay started
    int current_tick = 0;

    // Adaptive GO threshold
    float go_threshold = 0.5f;
    float base_p_delay = 0.02f;
    OccupancyMap occ;

    enum ResolveState { UNRESOLVED, RESOLVING, GO_RESOLVED, STOP_RESOLVED };

    bool resolve_agent(SharedEnvironment* env, int agent_id,
                       std::vector<ResolveState>& rstate,
                       std::vector<ExecutionCommand>& commands,
                       int depth);

    // Estimate probability that blocker will clear target cell within K ticks
    float estimate_clear_probability(SharedEnvironment* env, int blocker, int agent_id);
};
