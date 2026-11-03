#pragma once
#include "Tasks.h"
#include "SharedEnv.h"
#include "my_scheduler/my_scheduler.h"


class TaskScheduler
{
    public:
        SharedEnvironment* env;
        MyScheduler myScheduler {env};

        TaskScheduler(SharedEnvironment* env): env(env){};
        TaskScheduler(){env = new SharedEnvironment();};
        virtual ~TaskScheduler(){delete env;};
        virtual void initialize(int preprocess_time_limit);
        virtual void plan(int time_limit, std::vector<int> & proposed_schedule);

        virtual void setMaputils(MapUtils* schedulerMaputils, MapUtils* orderMaputils, MapUtils* plannerMaputils);
};