#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include "WarehouseOpt.h"


class TaskScheduler
{
    public:
        SharedEnvironment* env;
        WarehouseOpt warehouse_opt;
        ObservedCongestion obs_congestion;

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler(){delete env;};
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);
};