#pragma once
// ============================================================================
// PREOPEN BATCH ELIGIBILITY (SPEC §"Gate + knobs + eligibility (author A2)")
//
// `preopen_batch_eligible(env)` is the small, testable free function that
// decides whether the map is a valid target for the parallel batch
// pre-open errand rematch. It is checked together with the (default-OFF)
// PreopenBatchGate::enabled(env) at the sanctioned insertion point (the parent
// wires the branch, NOT this pass):
//
//     if (PreopenBatchGate::enabled(env) && preopen_batch_eligible(env)) {
//         g_preopen_batch.rematch(env, sched, endtime);   // atomic
//         return;
//     }
//
// It is placed in the GLOBAL namespace so the unqualified call above resolves
// from refine_assignments (which lives in the global namespace), mirroring
// preopen_eligibility.h::preopen_eligible.
//
// TARGET SET: the batch matcher is an explicit default-OFF experiment for the
// large-agent classes where a rotating, window-budgeted, multi-threaded batch
// can pay off. It REUSES the existing
// DPFork::identify_map registry (map_config.h) instead of inventing a wall
// signature, so the eligible set can never drift from the per-map pins.
//
// GROUND TRUTH (map_config.h identify_map, verified this pass):
//   * the orz signature  (r==656,  c==1491)                  returns name "orz900d"
//   * BOTH iron signatures (r==1912,c==1800 AND the transpose
//     r==1800,c==1912)                                       return name "iron"
// A LITERAL strcmp(name,"orz")==0 would NEVER match the real orz map (its name
// is "orz900d") and would make this feature permanently inert on orz -- the
// exact inert-feature trap the has_maze_wall_signature comment in map_config.h
// warns against. So match by PREFIX:
//   * name begins with "orz"  (=> "orz900d", or a future bare "orz")
//   * name begins with "iron" (=> "iron", or a future "iron_harvest")
// The exact name checks below add fulfill and random without accidentally
// admitting the ambiguous "random-or-room" fallback class.
//
// This header does NOT modify identify_map or any per-map pin (SPEC
// non-negotiable). identify_map is O(1) on the orz/iron dimension branches (no
// per-cell scan), and this gate is evaluated once per scheduling window (never
// on a per-agent / per-tick / per-batch path), so it is free of the hot-path
// cost the SPEC forbids.
// ============================================================================

#include <cstring>

#include "map_config.h"  // DPFork::identify_map (+ SharedEnvironment via SharedEnv.h)

inline bool preopen_batch_eligible(const SharedEnvironment* env) {
    // Null-guard first: identify_map dereferences env->rows / env->cols.
    if (env == nullptr) return false;
    const DPFork::MapConfig mc = DPFork::identify_map(env);
    if (mc.name == nullptr) return false;
    // "boston" added 2026-07-16 for the bos suitability screen: 2-point
    // long-leg tasks (p50=167) like orz/iron, but a mid-size 98k-cell map
    // where exact tables fit and guide A* is far cheaper -- the churn-toxicity
    // boundary (guide saturation) may not apply. Gate stays default-OFF.
    return DPFork::has_room_wall_signature(env) ||
           std::strncmp(mc.name, "orz", 3) == 0 ||
           std::strncmp(mc.name, "iron", 4) == 0 ||
           std::strncmp(mc.name, "boston", 6) == 0 ||
           std::strcmp(mc.name, "random") == 0 ||
           std::strcmp(mc.name, "fulfill") == 0;
}
