#include <cassert>
#include <iostream>
#include <vector>

#include "SharedEnv.h"
#include "combined_track_scheduler.h"

int main()
{
    SharedEnvironment env;
    env.curr_task_schedule = {4, 5, -1};

    {
        std::vector<int> proposed_schedule = {7, 8, 9};
        CombinedTrackScheduler::seed_proposed_schedule(env, proposed_schedule);
        assert((proposed_schedule == std::vector<int>{7, 8, 9}));
    }

    {
        std::vector<int> proposed_schedule;
        CombinedTrackScheduler::seed_proposed_schedule(env, proposed_schedule);
        assert(proposed_schedule == env.curr_task_schedule);
    }

    {
        std::vector<int> proposed_schedule = {42};
        CombinedTrackScheduler::seed_proposed_schedule(env, proposed_schedule);
        assert(proposed_schedule == env.curr_task_schedule);
    }

    std::cout << "combined_scheduler_regression test passed" << std::endl;
    return 0;
}
