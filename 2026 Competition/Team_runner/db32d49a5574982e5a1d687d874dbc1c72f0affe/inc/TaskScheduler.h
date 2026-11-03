#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include "custom_scheduler/scheduler.h"


class TaskScheduler
{
    public:
        SharedEnvironment* env;
        CustomScheduler::MyScheduler my_scheduler;

        TaskScheduler(SharedEnvironment* env): env(env), my_scheduler(env){};
        TaskScheduler(): env(new SharedEnvironment()), my_scheduler(env){};
        virtual ~TaskScheduler(){delete env;};
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);
};
