#pragma once
#include "SharedEnv.h"
#include "Plan.h"
#include <vector>

class IPlannerStrategy {
public:
    virtual ~IPlannerStrategy() = default;
    virtual void initialize(SharedEnvironment* env, int preprocess_time_limit) = 0;
    virtual void plan(SharedEnvironment* env, int time_limit, Plan& plan) = 0;
};
