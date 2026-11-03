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

    // Время последнего вызова scheduler->plan / planner->plan в миллисекундах.
    // Заполняется в compute(); читать из BaseSystem после task_td.join() —
    // join даёт happens-before, поэтому значения видны без атомиков. До
    // первого compute() остаются -1.
    double last_scheduler_ms = -1.0;
    double last_planner_ms = -1.0;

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
	virtual ~Entry(){delete env;};


    virtual void initialize(int preprocess_time_limit);

    // return next actions and the proposed task schedule for all agents
    virtual void compute(int time_limit, Plan & plan, std::vector<int> & proposed_schedule);

    void update_goal_locations(std::vector<int> & proposed_schedule);
};