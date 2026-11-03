#ifndef MY_SCHEDULER_H
#define MY_SCHEDULER_H

// =====================================================================
// Participant-owned task scheduler module (LoRR 2026).
//
// SUBMISSION NOTE: the eval server reverts every unmodifiable file,
// including default_planner/scheduler.cpp. So this module is a *fork*:
// it re-implements the default greedy scheduler from scratch (no call
// into DefaultPlanner::schedule_plan) plus two re-optimizing candidates.
// It is wired in from src/TaskScheduler.cpp (a modifiable track file).
//
// FOUR RUN MODES, selected at run time by the env var MY_SCHEDULER:
//   "default" -> byte-for-byte the start-kit greedy scheduler (baseline).
//   "c2"      -> Regret-k anytime insertion (primary candidate).
//   "c1"      -> Bounded global re-matching (sparse auction LAP).
//   "c1plus"  -> c1 + imminent-pickup locking (radius 3, gated off on small/
//                tight maps where it deadlocks). The shipped/benchmarked mode.
//                Incumbency bonus benched neutral/negative and is DROPPED
//                (default 0). With SCHED_LOCK_RADIUS=0 (and SCHED_INCUMBENCY=0)
//                it is byte-identical to "c1"; "c1" itself always forces both
//                to 0 for the A/B baseline.
// Unset / unrecognized -> compile-time default (SCHED_DEFAULT_MODE,
// itself defaulting to C1PLUS, the shipped mode). A compile-time override
// SCHED_FORCE_MODE (=0 default / 1 c2 / 2 c1 / 3 c1plus) pins the mode and
// ignores the env var, for an A/B build that cannot be misconfigured.
//
// CAN'T-REGRESS GUARANTEE: C1 and C2 first run the forked default greedy
// to produce a *seed* assignment, then try to improve it over the
// reassignable pool (agents not locked to an opened task x tasks with
// idx_next_loc==0 -- the legal reassignment lever). The improved
// assignment is accepted ONLY if it strictly dominates the seed on
// (coverage, then makespan-sum). On timeout, or if no strict
// improvement is found, the seed (== default result) is returned. Worst
// case therefore equals the default scheduler exactly.
// =====================================================================

#include "SharedEnv.h"
#include <vector>

namespace MyScheduler {

enum SchedMode { MODE_DEFAULT = 0, MODE_C2 = 1, MODE_C1 = 2, MODE_C1PLUS = 3 };

// Resolve the active mode once (env var / compile defines) and cache it.
SchedMode active_mode();

// Forked counterparts of DefaultPlanner::schedule_initialize / schedule_plan.
void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env);
void schedule_plan(int time_limit, std::vector<int>& proposed_schedule,
                   SharedEnvironment* env);

}  // namespace MyScheduler

#endif  // MY_SCHEDULER_H
