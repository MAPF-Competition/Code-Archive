#pragma once
#include <ctime>

#include <ash/traffic_planner/Algorithm.hpp>

#include "ActionModel.h"
#include "Plan.h"
#include "SharedEnv.h"

class MAPFPlanner
{
public:
    SharedEnvironment* env;

    MAPFPlanner(SharedEnvironment* env) : env(env) {};
    MAPFPlanner() { env = new SharedEnvironment(); };
    virtual ~MAPFPlanner() { delete env; };

    virtual void initialize(int preprocess_time_limit);

    // return next states for all agents
    virtual void plan(int time_limit, Plan& plan);

private:
    std::unique_ptr<ash::traffic_planner::Algorithm> _algorithm;
};
