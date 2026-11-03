#pragma once
#include "ISchedulerStrategy.h"
#include <unordered_set>
#include <vector>

// Flow-Aware Scheduler (S4)
// Like greedy but with congestion penalty:
// cost(agent, task) = distance + alpha * agents_near_path
// Tracks density around each cell to penalize congested routes.

class FlowAware : public ISchedulerStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    void plan(SharedEnvironment* env, int time_limit,
              std::vector<int>& proposed_schedule) override;
private:
    std::unordered_set<int> free_agents;
    std::unordered_set<int> free_tasks;
    std::vector<int> agent_density;  // Per-cell count of nearby agents
    float alpha = 0.5f;             // Congestion penalty weight

    void update_density(SharedEnvironment* env);
    int compute_cost(SharedEnvironment* env, int agent, int task);
};
