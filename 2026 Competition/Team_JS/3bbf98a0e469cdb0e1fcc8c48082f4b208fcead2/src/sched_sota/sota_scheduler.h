#pragma once
//
// SOTA scheduler (LoRR 2026 Scheduler track) — isolated candidate.
//
// Drop-in replacement for the default greedy task scheduler. It computes
// agent->task assignments that aim to maximize lifelong throughput while staying
// strictly inside the per-call wall-clock budget.
//
// Design goals (motivated by the prior DASH failure analysis):
//   * GLOBAL matching, not per-agent greedy: pool bounded candidate edges and
//     assign cheapest-first with a 1-agent/1-task constraint -> lower total
//     travel and order-independent / deterministic.
//   * CONGESTION SPREADING: a soft per-destination-region cap discourages
//     funnelling many agents into one cluster (the throughput killer on dense
//     maps like Fulfilment/Iron), with an uncapped second pass so no agent is
//     ever left unassigned just because of the cap.
//   * SCALE-SAFE candidate generation: spatial buckets give each agent only its
//     K nearest candidate tasks, bounding the expensive get_h() heuristic calls
//     (the default scores every task for every agent -> truncates / assigns
//     nothing on huge maps, the root cause of the rand-A=0 catastrophe).
//   * DEADLINE-SAFE: a hard wall-clock guard; if the budget runs low the scorer
//     degrades from accurate get_h() to O(1) Manhattan and stops cleanly with a
//     partial (still valid) assignment, never overrunning and never returning
//     nothing.
//
// Only free agents are assigned to assignable (unopened, unassigned, unfinished)
// tasks, so the produced schedule is always valid under the start-kit firewall.
//
// This file lives entirely under src/sched_sota/ and is wired in through
// src/TaskScheduler.cpp; it does not touch the protected default planner /
// executor, matching the Scheduler-track rules.

#include "SharedEnv.h"

#include <vector>

namespace sched_sota {

void initialize(int preprocess_time_limit, SharedEnvironment* env);

// Fills proposed_schedule[agent] = task_id (or -1) for every agent, within
// time_limit_ms wall-clock milliseconds.
void plan(int time_limit_ms, std::vector<int>& proposed_schedule, SharedEnvironment* env);

}  // namespace sched_sota
