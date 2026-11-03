#pragma once
#include <ctime>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "Plan.h"

#include <Planner/eplanner.hpp>


class MAPFPlanner
{
public:
    SharedEnvironment* env;
    EPlanner eplanner;
    explicit MAPFPlanner(SharedEnvironment *env) : env(env), eplanner(env){}   

    MAPFPlanner(){env = new SharedEnvironment();};
	virtual ~MAPFPlanner(){delete env;};


    virtual void initialize(int preprocess_time_limit);

    // return next states for all agents
    virtual void plan(int time_limit, Plan & plan);

};
