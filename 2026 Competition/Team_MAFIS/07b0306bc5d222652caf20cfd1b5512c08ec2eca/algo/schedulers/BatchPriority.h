#pragma once
#include "ISchedulerStrategy.h"
#include <unordered_set>

// Batch Priority Scheduler (S2)
// Instead of greedy sequential assignment (agent by agent),
// scores ALL (agent, task) pairs and assigns best pair first.
// Avoids the ordering problem where greedy assigns agent A to task X,
// leaving agent B with only far tasks.

class BatchPriority : public ISchedulerStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    void plan(SharedEnvironment* env, int time_limit,
              std::vector<int>& proposed_schedule) override;
private:
    std::unordered_set<int> free_agents;
    std::unordered_set<int> free_tasks;
};
