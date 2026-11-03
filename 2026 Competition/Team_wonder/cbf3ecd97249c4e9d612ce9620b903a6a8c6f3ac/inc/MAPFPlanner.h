#pragma once

#include "Plan.h"
#include "SharedEnv.h"

#include <memory>

class MAPFPlannerWarehouse;

class MAPFPlanner
{
public:
    SharedEnvironment* env;

    MAPFPlanner(SharedEnvironment* env);
    MAPFPlanner();
    virtual ~MAPFPlanner();

    virtual void initialize(int preprocess_time_limit);
    virtual void plan(int time_limit, Plan& plan);

private:
    std::unique_ptr<MAPFPlannerWarehouse> warehouse_planner;
};
