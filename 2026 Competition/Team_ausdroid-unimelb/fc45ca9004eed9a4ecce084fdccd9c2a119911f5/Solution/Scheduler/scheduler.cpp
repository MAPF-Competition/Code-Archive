#include <Scheduler/scheduler.hpp>

#include <chrono>

MyScheduler::MyScheduler(SharedEnvironment *env) : env(env), solver(env)
{
}

void MyScheduler::initialize(int /*preprocess_time_limit*/)
{
}

void MyScheduler::plan(int time_limit, std::vector<int> &proposed_schedule)
{
    if (!env) {
        proposed_schedule.clear();
        return;
    }

    const auto end_time = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    solver.update();
    solver.triv_solve(end_time);
    solver.solve(end_time);
    proposed_schedule = solver.get_schedule(end_time);
}