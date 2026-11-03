#pragma once
#include <ctime>
#include <algorithm>
#include <cmath>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "Plan.h"


class MAPFPlanner
{
public:
    SharedEnvironment* env;

	MAPFPlanner(SharedEnvironment* env): env(env){};
    MAPFPlanner(){env = new SharedEnvironment();};
	virtual ~MAPFPlanner(){delete env;};


    virtual void initialize(int preprocess_time_limit);

    static int min_plan_steps_for_window(int min_planner_communication_time, int action_time, int max_counter)
    {
        const int denominator = action_time * max_counter;
        if (denominator <= 0)
        {
            return 1;
        }
        const double window = static_cast<double>(min_planner_communication_time) / denominator;
        return std::max(static_cast<int>(std::ceil(window)), 1);
    }

    // return next states for all agents
    virtual void plan(int time_limit, Plan & plan);

};
