#pragma once

#include <SharedEnv.h>

#include <Scheduler/scheduler_solver.hpp>

struct MyScheduler
{
    SharedEnvironment *env = nullptr;
    SchedulerSolver solver;

    MyScheduler() = default;
    explicit MyScheduler(SharedEnvironment *env);

    void initialize(int preprocess_time_limit);
    void plan(int time_limit, std::vector<int> &proposed_schedule);
};