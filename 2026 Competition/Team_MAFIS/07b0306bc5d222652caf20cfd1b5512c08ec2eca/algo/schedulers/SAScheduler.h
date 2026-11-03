#pragma once
#include "ISchedulerStrategy.h"
#include <unordered_set>
#include <random>

// Simulated Annealing Scheduler (S3)
// Start from greedy assignment, iteratively perturb with:
// - Swap: exchange tasks between two agents
// - Move: reassign one task to a different agent
// Accept worse solutions with decreasing probability.

class SAScheduler : public ISchedulerStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    void plan(SharedEnvironment* env, int time_limit,
              std::vector<int>& proposed_schedule) override;
private:
    std::unordered_set<int> free_agents;
    std::unordered_set<int> free_tasks;
    std::mt19937 rng{42};

    int compute_assignment_cost(SharedEnvironment* env, int agent, int task);
};
