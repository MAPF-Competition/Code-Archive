#pragma once
// ============================================================================
// src/dp_fork/dist_seal.h -- EAGER-SEAL the lifelong dist-to-path caches so the
// PIBT rollout's get_gp_h queries become READ-ONLY. This is the prerequisite
// for racing the multi-step rollout across threads with NO locks and NO
// per-thread distance copies -- exactly how the winning teams parallelise
// (RAPID/SYSU share one precomputed read-only HeuristicTable across all OpenMP
// workers; NMS copies a read-only table per thread). Our default heuristic is
// LAZY: get_source_2_path (default_planner/heuristics.cpp) does a BFS that
// inserts into dp.dist2path on cache-miss, so two threads querying the same
// agent would race. See memory project_winner_parallel_racing.
//
// We do NOT edit default_planner (it is overwritten in every eval track).
// Instead we DRAIN each lazy Dist2Path to completion in the SINGLE-THREADED
// build phase, by querying an unreachable sentinel source (-1): get_source_2_
// path then runs its frontier loop to exhaustion (the `source == curr.id`
// early-return can never fire for -1), emptying dp.open into dp.dist2path and
// returning MAX. After that drain, every later get_source_2_path call can only
// hit the cache or return MAX with dp.open already empty -- it NEVER inserts,
// so concurrent reads from many rollout threads are safe.
//
// Parity: draining only PRE-FILLS the cache that the lazy path would fill on
// demand; BFS distances are deterministic, so per-cell results are identical
// and the sealed rollout produces the SAME plan as the unsealed one.
// ============================================================================

#include "SharedEnv.h"
#include "TrajLNS.h"
#include "heuristics.h"

namespace DPFork {

// Drain one Dist2Path so later queries are pure reads. -1 never equals a cell
// id, so get_source_2_path drains the whole BFS frontier then returns MAX,
// leaving dp.open empty.
inline void drain_dist2path(DefaultPlanner::Dist2Path& dp,
                            SharedEnvironment* env,
                            DefaultPlanner::Neighbors& nbr) {
    DefaultPlanner::get_source_2_path(dp, env, -1, &nbr);
}

// Seal every per-agent dist-to-path cache the rollout will read. Returns the
// number actually drained (for instrumentation). Single-threaded build phase
// ONLY -- must run before any parallel rollout reads traj_dists.
inline int seal_traj_dists(DefaultPlanner::TrajLNS& lns) {
    int drained = 0;
    const int n = lns.env->num_of_agents;
    for (int i = 0; i < n; i++) {
        if (!lns.traj_dists[i].empty()) {
            drain_dist2path(lns.traj_dists[i], lns.env, lns.neighbors);
            ++drained;
        }
    }
    return drained;
}

// Drain one per-goal HeuristicTable so later get_heuristic() queries are pure
// reads. SAME sentinel trick as drain_dist2path: -1 never equals a cell id, so
// get_heuristic's `source == curr.location` early-return can never fire -- the
// BFS frontier runs to exhaustion, emptying ht.open into ht.htable and
// returning MAX_TIMESTEP. After this drain every later get_heuristic call hits
// the cache or returns MAX with ht.open already empty -- it NEVER inserts, so
// concurrent reads from many rollout threads are safe.
inline void drain_heuristic(DefaultPlanner::HeuristicTable& ht,
                            SharedEnvironment* env,
                            DefaultPlanner::Neighbors& nbr) {
    DefaultPlanner::get_heuristic(ht, env, -1, &nbr);
}

// Seal the per-goal heuristic tables the SMALL-MAP get_gp_h fallback reads
// (pibt.cpp: when traj_dists[ai] is empty, get_gp_h indexes lns.heuristics with
// operator[], which LAZILY *inserts* a default table on a key MISS -- a
// structural mutation of the shared map that seal_traj_dists does NOT cover).
//
// CRITICAL (race #2, dummy goals): an absent key is the common case for IDLE
// agents -- their tasks[i] is dummy_goals[i] == the agent's own start cell,
// which setup never init_heuristic'd (only real goal cells get a table). So the
// rollout's `lns.heuristics[dummy]` would INSERT concurrently from many worker
// threads -> rehash -> SIGABRT/corruption. find()+skip does NOT close this: it
// leaves the absent key absent, so the worker still inserts it. The seal must
// therefore CREATE-AND-DRAIN every distinct tasks[i] goal (including dummies):
// touch lns.heuristics[goal] via operator[] HERE (single-threaded), so the key
// is guaranteed PRESENT, then drain the (possibly empty) table to completion.
// After this, every worker operator[] is a pure lookup of an existing key and
// every get_heuristic call hits the sealed cache -- no structural mutation, no
// frontier insert. Idempotent (a shared goal is created/drained once; the
// repeat is a cache hit). Returns the number of distinct goals sealed.
// Single-threaded build phase ONLY.
inline int seal_heuristics(DefaultPlanner::TrajLNS& lns) {
    int sealed = 0;
    const int n = lns.env->num_of_agents;
    for (int i = 0; i < n; i++) {
        const int goal = lns.tasks[i];
        if (goal < 0) continue;
        // operator[] FORCES insertion of the key on a miss (the exact mutation
        // the parallel rollout would otherwise do, but done here under the
        // single-threaded build phase). Drain runs the BFS to exhaustion for a
        // real-goal table, or is a no-op fast-return for a freshly-inserted
        // empty (dummy-goal) table -- either way ht.open ends empty, so later
        // get_heuristic reads never insert.
        DefaultPlanner::HeuristicTable& ht = lns.heuristics[goal];
        drain_heuristic(ht, lns.env, lns.neighbors);
        ++sealed;
    }
    return sealed;
}

}  // namespace DPFork
