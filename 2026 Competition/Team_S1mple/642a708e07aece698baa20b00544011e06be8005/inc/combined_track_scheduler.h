#pragma once

#include "TaskScheduler.h"

namespace CombinedTrackScheduler {

inline void seed_proposed_schedule(
    const SharedEnvironment& env,
    std::vector<int>& proposed_schedule)
{
    if (proposed_schedule.size() != env.curr_task_schedule.size())
    {
        proposed_schedule = env.curr_task_schedule;
    }
}

void initialize(TaskScheduler& scheduler, int preprocess_time_limit);
void plan(TaskScheduler& scheduler, int time_limit, std::vector<int>& proposed_schedule);
void flush_iron_long_run_rhythm_diagnostics(const SharedEnvironment& env);

} // namespace CombinedTrackScheduler
