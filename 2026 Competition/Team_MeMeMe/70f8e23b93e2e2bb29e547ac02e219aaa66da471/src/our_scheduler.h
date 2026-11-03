#ifndef OUR_SCHEDULER_H
#define OUR_SCHEDULER_H

// OUR task scheduler (RUN 8): auction — k-visit BFS wavefront candidates -> errand-chain
// cost -> global greedy accept -> 2-opt -> RESWAP soft-commitment re-diversion.
// Measured at +210% over the stock scheduler on the competition REFERENCE planner.
//
// WHY THIS FILE EXISTS (read before moving anything back into default_planner/):
// `default_planner/` is on the competition's "unmodified files" list FOR EVERY TRACK, and
// the evaluator OVERWRITES every file in it with the start-kit original before building
// (Evaluation_Environment.md, step 2). Our scheduler used to live in
// default_planner/scheduler.cpp — it would have been DELETED before the build, and we would
// have scored the stock baseline. Our code must live in `src/`, which is ours to fill in
// (Prepare_Your_Submission.md: Scheduler -> inc/TaskScheduler.h, src/TaskScheduler.cpp).
//
// The pristine `default_planner/scheduler.cpp` still ships and compiles; it is never called.
// Our copy's globals are `static` and its entry points renamed, so they cannot collide.
//
// Derived from the start-kit default scheduler (MIT: "use, copy, modify"). We do not modify
// any protected file; we only include/call their public API.

#include "SharedEnv.h"
#include "Types.h"
#include <vector>

namespace DefaultPlanner {

    // Named our_* so they cannot clash with the pristine DefaultPlanner::schedule_initialize
    // / schedule_plan, which still exist in the binary.
    void our_schedule_initialize(int preprocess_time_limit, SharedEnvironment* env);

    // proposed_schedule[i] = task_id for agent i, or -1 for "no task" (official contract).
    void our_schedule_plan(int time_limit, std::vector<int> & proposed_schedule,
                           SharedEnvironment* env);

}

#endif
