#pragma once
#include <ctime>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "Plan.h"

struct MAPFPlannerState;

class MAPFPlanner
{
public:
    SharedEnvironment* env;

	MAPFPlanner(SharedEnvironment* env);
    MAPFPlanner();
	virtual ~MAPFPlanner();


    virtual void initialize(int preprocess_time_limit);

    // return next states for all agents
    virtual void plan(int time_limit, Plan & plan);

private:
    MAPFPlannerState* state;
};
