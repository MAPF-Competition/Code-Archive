#pragma once
#include "IPlannerStrategy.h"

class DefaultPIBT : public IPlannerStrategy {
public:
    void initialize(SharedEnvironment* env, int preprocess_time_limit) override;
    void plan(SharedEnvironment* env, int time_limit, Plan& plan) override;
};
