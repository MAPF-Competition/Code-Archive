#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include "gopt_scheduler.hpp"

#include <cstdlib>
#include <cstring>
#include <fstream>

// LORR_FORCE_FIRST (rollout GT): on the FIRST plan() call, AFTER the normal
// scheduler has run (so its internal bookkeeping stays consistent), OVERLAY the
// assignments listed in the given file (lines "agent task") onto proposed_schedule
// — only the listed agents are overridden; everyone else keeps the scheduler's
// healthy choice. Used by the offline rollout labeler to steer the free agents to
// a specific candidate assignment, then roll the real planner/scheduler forward.
// (Replacing the whole schedule instead desynced the gopt statics and stalled all
// the unlisted agents — measured: throughput collapsed ~77 -> ~14.)
static bool g_forced_done = false;
static void overlay_forced_first(std::vector<int>& proposed_schedule) {
    if (g_forced_done) return;
    const char* ff = std::getenv("LORR_FORCE_FIRST");
    if (!ff) return;
    g_forced_done = true;
    std::ifstream f(ff);
    if (!f) return;
    int a, t;
    while (f >> a >> t) {
        if (a >= 0 && a < (int)proposed_schedule.size()) proposed_schedule[a] = t;
    }
}

// Our task scheduler is the DEFAULT (regret-guided destroy LNS, see gopt_scheduler.cpp).
// Set env LORR_SCHED=default to fall back to the shipped greedy scheduler; set it to any
// other gopt_* mode (research) to select a variant. Unset => our submission default.
static bool use_gopt() {
    const char* s = std::getenv("LORR_SCHED");
    if (s && std::strcmp(s, "default") == 0) return false;   // explicit opt-out to shipped greedy
    return true;
}

/**
 * Initializes the task scheduler with a given time limit for preprocessing.
 * 
 * This function prepares the task scheduler by allocating up to half of the given preprocessing time limit 
 * and adjust for a specified tolerance to account for potential timing errors. 
 * It ensures that initialization does not exceed the allocated time.
 * 
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 *
 */
void TaskScheduler::initialize(int preprocess_time_limit)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);    
}

/**
 * Plans a task schedule within a specified time limit.
 * 
 * This function schedules tasks by calling shedule_plan function in default planner with half of the given time limit,
 * adjusted for timing error tolerance. The planned schedule is output to the provided schedule vector.
 * 
 * @param time_limit The total time limit allocated for scheduling (in milliseconds).
 * @param proposed_schedule A reference to a vector that will be populated with the proposed schedule (next task id for each agent).
 */

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    if (use_gopt()) {
        // Corridor-map routing: on warehouse-style low-branching maps the global
        // min-sum matching loses to the shipped per-agent nearest greedy (measured:
        // warehouse default 1826 > gopt 1672). Route those to the shipped scheduler;
        // every other domain keeps the gopt LNS that wins there.
        if (GOpt::is_corridor_map(env)) {
            DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
            overlay_forced_first(proposed_schedule);
            return;
        }
        // GOpt::schedule has an internal greedy completeness fallback; this outer
        // guard is a last resort so a crash on an unexpected instance degrades to
        // the shipped greedy scheduler instead of zeroing the whole instance.
        try {
            GOpt::schedule(env, proposed_schedule, limit);
            overlay_forced_first(proposed_schedule);
            return;
        } catch (...) {
            DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
            overlay_forced_first(proposed_schedule);
            return;
        }
    }
    DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
    overlay_forced_first(proposed_schedule);
}
