#pragma once
#include "SharedEnv.h"
#include <vector>

class ISchedulerStrategy {
public:
    virtual ~ISchedulerStrategy() = default;
    virtual void initialize(SharedEnvironment* env, int preprocess_time_limit) = 0;
    virtual void plan(SharedEnvironment* env, int time_limit,
                      std::vector<int>& proposed_schedule) = 0;
};
