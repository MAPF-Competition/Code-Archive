#pragma once

#include "SharedEnv.h"
#include "Tasks.h"

#include <vector>

class TaskScheduler
{
public:
    SharedEnvironment* env;

    explicit TaskScheduler(SharedEnvironment* shared_env) : env(shared_env) {}
    TaskScheduler() : env(new SharedEnvironment()) {}
    virtual ~TaskScheduler() { delete env; }

    virtual void initialize(int preprocess_time_limit);
    virtual void plan(int time_limit, std::vector<int>& proposed_schedule);
};
