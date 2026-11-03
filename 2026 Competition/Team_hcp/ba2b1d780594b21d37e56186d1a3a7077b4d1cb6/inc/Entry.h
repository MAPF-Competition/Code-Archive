#pragma once
#include <ctime>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "Plan.h"
#include "MAPFPlanner.h"
#include "TaskScheduler.h"


class Entry
{
public:
    SharedEnvironment* env;
    MAPFPlanner* planner;
    TaskScheduler* scheduler;

    MapUtils* schedulerMaputils;
    MapUtils* orderMaputils;
    MapUtils* plannerMaputils;

    Entry(SharedEnvironment* env): env(env)
    {
        planner = new MAPFPlanner(env);

        schedulerMaputils = new MapUtils(env);
        orderMaputils = new MapUtils(env);
        plannerMaputils = new MapUtils(env);

    };
    Entry()
    {
        env = new SharedEnvironment();
        planner = new MAPFPlanner(env);
        scheduler = new TaskScheduler(env);

        schedulerMaputils = new MapUtils(env);
        orderMaputils = new MapUtils(env);
        plannerMaputils = new MapUtils(env);

    };
	virtual ~Entry(){delete env; delete schedulerMaputils; delete orderMaputils; delete plannerMaputils; };


    virtual void initialize(int preprocess_time_limit);

    // return next actions and the proposed task schedule for all agents
    virtual void compute(int time_limit, Plan & plan, std::vector<int> & proposed_schedule);

    void update_goal_locations(std::vector<int> & proposed_schedule);
};