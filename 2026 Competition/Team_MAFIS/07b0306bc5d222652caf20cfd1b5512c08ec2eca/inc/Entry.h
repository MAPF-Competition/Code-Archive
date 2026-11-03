#pragma once
#include <ctime>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "Plan.h"
#include "MAPFPlanner.h"
#include "TaskScheduler.h"

// Forward declarations for strategy interfaces
class IExecutorStrategy;
class ISchedulerStrategy;
class IPlannerStrategy;

class Entry
{
public:
    SharedEnvironment* env;
    MAPFPlanner* planner;
    TaskScheduler* scheduler;

    // Strategy pointers for modular algorithm selection
    IExecutorStrategy* executor_strategy = nullptr;
    ISchedulerStrategy* scheduler_strategy = nullptr;
    IPlannerStrategy* planner_strategy = nullptr;

	Entry(SharedEnvironment* env): env(env)
    {
        planner = new MAPFPlanner(env);
    };
    Entry()
    {
        env = new SharedEnvironment();
        planner = new MAPFPlanner(env);
        scheduler = new TaskScheduler(env);

    };
	virtual ~Entry(){
        delete executor_strategy;
        delete scheduler_strategy;
        delete planner_strategy;
        delete env;
    };


    virtual void initialize(int preprocess_time_limit);

    // return next actions and the proposed task schedule for all agents
    virtual void compute(int time_limit, Plan & plan, std::vector<int> & proposed_schedule);

    void update_goal_locations(std::vector<int> & proposed_schedule);
};