#pragma once
#include "ISchedulerStrategy.h"

class GreedyNearest : public ISchedulerStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    void plan(SharedEnvironment* env, int time_limit,
              std::vector<int>& proposed_schedule) override;
};
