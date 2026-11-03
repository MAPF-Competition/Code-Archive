#include "TaskScheduler.h"
#include "../my_planner/my_scheduler.h"
#include "../default_planner/scheduler.h"
#include "const.h"
#include <cstdlib>

// LORR_REF_SCHED=1 routes to the STOCK reference scheduler (default_planner greedy
// makespan matching) instead of MyScheduler. Lets us A/B "our scheduler vs doing
// nothing" on the IDENTICAL binary (same reference planner/executor/entry) — the
// honest floor for the scheduler track. Diagnostic only; never set at eval.
static bool ref_sched() {
    static int v = []{ const char* e = std::getenv("LORR_REF_SCHED"); return e ? std::atoi(e) : 0; }();
    return v != 0;
}

// LORR_SCHED_TSPLIT=<denominator> overrides the scheduler/planner time split for
// the large bucket (orz). On the scheduler track the REFERENCE planner is the
// bottleneck, so giving the planner more wall-clock (a larger denominator =
// smaller scheduler slice) may matter more than on Combined. Default keeps the
// calibrated per-bucket split.
static int tsplit_override() {
    static int v = []{ const char* e = std::getenv("LORR_SCHED_TSPLIT"); return e ? std::atoi(e) : 0; }();
    return v;
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    if (ref_sched()) { DefaultPlanner::schedule_initialize(preprocess_time_limit, env); return; }
    int limit = preprocess_time_limit/2;
    MyScheduler::initialize(limit, env);
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    if (ref_sched()) {
        // reference uses at most half of time_limit (leaves the rest for the planner)
        DefaultPlanner::schedule_plan(time_limit / 2, proposed_schedule, env);
        return;
    }
    // Minimize scheduler time — planner's anytime FW is the #1 lever
    int n = env->num_of_agents;
    int limit;
    if (int d = tsplit_override()) {
        limit = time_limit / d;
    } else if (n <= 200) {
        limit = time_limit / 15;     // tiny: Hungarian instant
    } else if (n <= 1000) {
        limit = time_limit / 8;      // medium: still fast
    } else {
        limit = time_limit / 5;      // large: spatial greedy needs time
    }
    MyScheduler::plan(limit, proposed_schedule, env);
}
