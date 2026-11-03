#pragma once
// ============================================================================
// src/dp_fork/readonly_h.h -- thread-local READ-ONLY mode for the rollout
// heuristic (get_gp_h). The parallel restart-racing workers need the shared
// lazy caches (TrajLNS.traj_dists / TrajLNS.heuristics) to be safe for
// concurrent reads. The previous answer, dist_seal.h's eager full drain, is a
// measured catastrophe on large maps: on orz (~1M cells x 1800 agents) it
// inflated RSS 2.0 -> 16.3 GB and burned ~0.5 s per episode, starving every
// deadline-polled subsystem (guide A*, FW, the race itself: ran=0) and
// collapsing throughput to zero tasks.
//
// This seam replaces the drain with the opposite discipline: workers run with
// HReadonly ON, and get_gp_h answers from the caches WITHOUT EVER INSERTING --
// a labeled cache hit returns exactly the lazy value; a miss falls back to the
// same ALT/Manhattan bound the empty-cache branch already uses. The cache
// state is frozen for the duration of the race, so every worker sees an
// identical, immutable view (determinism preserved, R5) at zero seal cost.
//
// The flag is thread_local: the main planning thread keeps byte-identical
// lazy semantics, and a worker's Guard can never leak across threads.
// Framework-free on purpose (tests/readonly_gph_test.cpp compiles it
// standalone); the get_gp_h consultation lives in src/dp_fork/pibt.cpp and
// the Guard placement in planner.cpp run_restart_racing.
// ============================================================================

#include "Types.h"

namespace DPFork {
namespace HReadonly {

inline bool& flag() {
    thread_local bool f = false;
    return f;
}

inline bool enabled() { return flag(); }

// RAII scope: ON inside, restores the previous state on exit.
struct Guard {
    bool prev;
    Guard() : prev(flag()) { flag() = true; }
    ~Guard() { flag() = prev; }
    Guard(const Guard&) = delete;
    Guard& operator=(const Guard&) = delete;
};

struct Probe {
    bool hit = false;
    int value = 0;
};

// Pure read of a Dist2Path cache. Hit iff the entry carries the CURRENT label
// and a finite cost -- the exact fast-path predicate of get_source_2_path
// (default_planner/heuristics.cpp), returning the same cost+togo sum that
// get_dist_2_path would return. Never touches dp.open, never inserts.
inline Probe probe_dist_2_path(const DefaultPlanner::Dist2Path& dp,
                               int source) {
    const auto it = dp.dist2path.find(source);
    if (it == dp.dist2path.end()) return {};
    const DefaultPlanner::d2p& entry = it->second;
    if (entry.label != dp.label || entry.cost >= MAX_TIMESTEP) return {};
    return {true, entry.cost + entry.togo};
}

// Pure read of a per-goal HeuristicTable (the small-map get_gp_h fallback).
// Hit iff a finite distance is already cached. Never drains ht.open, never
// inserts -- and the caller must use find() on lns.heuristics, never
// operator[], while read-only.
inline Probe probe_heuristic(const DefaultPlanner::HeuristicTable& ht,
                             int source) {
    const auto it = ht.htable.find(source);
    if (it == ht.htable.end() || it->second >= MAX_TIMESTEP) return {};
    return {true, it->second};
}

}  // namespace HReadonly
}  // namespace DPFork
