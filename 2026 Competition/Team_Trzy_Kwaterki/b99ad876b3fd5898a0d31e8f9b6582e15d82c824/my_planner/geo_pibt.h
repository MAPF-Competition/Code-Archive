#pragma once

// GeoPIBT: oracle-guided priority-based planner for huge maps.
//
// The sealed default planner drowns on multi-million-cell maps (lazy BFS
// tables, single-threaded Frank-Wolfe that cannot converge in-window). This
// replaces it per-bucket: PIBT-style stepping where each agent greedily
// descends the preprocess APSP oracle distance, with per-timestep cell
// reservations, swap avoidance, stuck-time priorities (which naturally form
// convoys — exactly what the geometric executor pipelines best), and a light
// per-block congestion penalty.
//
// One full pass over 10k agents x 5 steps costs ~milliseconds, so the
// remaining planning window runs an ENSEMBLE of randomized priority
// orderings on all cores and keeps the rollout with the most oracle-distance
// progress.

#include "SharedEnv.h"
#include <vector>

namespace GeoPIBT {

// plan `steps` actions per agent into `actions` (resized inside).
// goals: per-agent target cell (-1 = no target, treated as a low-priority
// holder that yields its cell but does not move).
// time_budget_ms bounds the ensemble size.
void plan(SharedEnvironment* env, const std::vector<int>& goals,
          std::vector<std::vector<Action>>& actions, int steps,
          int time_budget_ms, int ensemble_max);

// cliff-guard: zero all persistent priorities next round and require strict
// h-descent for the following `rounds` planning rounds (AUDIT_deadlock.md)
void trigger_recovery(int rounds);

}  // namespace GeoPIBT
