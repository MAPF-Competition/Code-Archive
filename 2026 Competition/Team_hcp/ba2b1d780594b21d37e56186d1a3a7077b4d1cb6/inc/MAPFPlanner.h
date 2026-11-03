#pragma once
#include <ctime>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "Plan.h"
#include "PIBT/PIBTSimu.h"
#include "map_utils/MapUtils.h"


class MAPFPlanner
{
public:
    SharedEnvironment* env;
    PIBTSimu pibtSimu {env};

	MAPFPlanner(SharedEnvironment* env): env(env){};
    MAPFPlanner(){env = new SharedEnvironment();};
	virtual ~MAPFPlanner(){delete env;};


    virtual void initialize(int preprocess_time_limit);

    // return next states for all agents
    virtual void plan(int time_limit, Plan & plan);

    virtual void setMaputils(MapUtils* schedulerMaputils, MapUtils* orderMaputils, MapUtils* plannerMaputils);

    bool city = false; bool game = false; bool random = false; bool iron = false; bool maze = false; bool room = false; bool whLarge = false; bool whSmall = false;

};
