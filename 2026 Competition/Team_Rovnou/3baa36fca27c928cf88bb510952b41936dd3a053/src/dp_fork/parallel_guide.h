#pragma once
#include "static_guidance.h"
#include "trajlns_metrics.h"
// Parallel guide-path build for large open maps (LORR_GUIDE_PAR, per-map
// default with env override).
//
// The single-threaded astar+lazy-heuristic guide-path loop in planner.cpp
// saturates at ~93 agents/cycle on iron (GUIDELOG: required 180 > processed 93
// at cap=2000), which caps the planner's per-cycle ROUTING THROUGHPUT and hence
// the fleet iron can keep moving (cap=800==cap=2000==~671 tasks). The map is
// huge/open/sparse with long-haul tasks, so this is NOT congestion -- it is the
// single thread. This runs the per-agent astars across hardware threads:
//   - a per-thread MemoryPool (the astar scratch; the framework TrajLNS holds
//     only one, and is organizer-owned so we manage extra pools here);
//   - the goal heuristic tables are pre-seeded by the planner (init_heuristic),
//     and each astar lazily fills only its OWN goal's table -- a hashed per-goal
//     mutex makes concurrent same-goal fills safe; distinct goals run lock-free;
//   - the flow field is READ-ONLY during the parallel phase; the flow writes
//     (remove_traj/add_traj/update_dist_2_path) run sequentially afterwards.
// Congestion maps (where the FW flow field matters) keep the sequential path:
// this is gated to is_large_map only, and enabled by map defaults only after
// measured validation.
#include <array>
#include <atomic>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <optional>
#include <thread>
#include <unordered_set>
#include <vector>

#include "TrajLNS.h"
#include "dist_oracle.h"
#include "goal_lock_registry.h"
#include "orient_h.h"
#include "search.h"
#include "flow.h"
#include "dp_common.h"
#include "Memory.h"

namespace DPFork {

// Per-map defaults published from map_config.h via scheduler/planner setup.
// guide_par off / batch 0 (= use env or the 128 fallback) by default.
inline bool& guide_par_map_default() { static bool v = false; return v; }
inline int&  guide_par_batch_map_default() { static int v = 0; return v; }
inline bool& guide_par_below_large_gate_map_default() { static bool v = false; return v; }

// Three-state resolver consulted by the planner gate. An explicitly SET
// LORR_GUIDE_PAR env OVERRIDES both ways (on/1 -> true; anything else such as
// "off"/"0" -> false, an A/B kill switch); when UNSET, fall back to the per-map
// default. So iron can ship guide_par ON while LORR_GUIDE_PAR=off still forces it
// off. Env presence/value cached once; the per-map default is read live (it is
// set once at planner setup, then constant).
inline bool guide_par_enabled() {
    static const int env_state = [] {
        const char* p = std::getenv("LORR_GUIDE_PAR");
        if (p == nullptr) return -1;  // unset -> use per-map default
        return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
    }();
    if (env_state >= 0) return env_state == 1;
    return guide_par_map_default();
}

// The old planner gate required is_large_map(env), which prevented explicit
// warehouse/fulfill experiments even when LORR_GUIDE_PAR=on. Keep the global
// 90k threshold intact for DistOracle/ALT, but allow maps that MapConfig marks
// as eligible to opt in below that threshold.
inline bool guide_par_allowed(const SharedEnvironment* env) {
    if (!guide_par_enabled()) return false;
    if (is_large_map(env)) return true;
    return guide_par_below_large_gate_map_default();
}

// Worker thread count for the guide-path parallel phase. Capped so the per-thread
// MemoryPool memory (~map.size() nodes each) stays bounded; LORR_GUIDE_PAR_T
// overrides for sweeps.
inline int guide_par_threads() {
    static const int t = [] {
        const char* p = std::getenv("LORR_GUIDE_PAR_T");
        int v = p != nullptr ? std::atoi(p) : 0;
        if (v <= 0) {
            unsigned hw = std::thread::hardware_concurrency();
            v = hw == 0 ? 4 : static_cast<int>(hw);
        }
        return std::max(1, std::min(v, 32));
    }();
    return t;
}

// Batch size for the parallel A* phase. A full-fleet batch is fastest but every
// route sees the same stale flow snapshot; on iron that regressed task count.
// Small batches let the sequential flow apply refresh congestion pressure while
// still parallelizing the expensive searches inside each batch.
inline int guide_par_batch_size(int work_size) {
    // env value cached (>0) or -1 when unset/invalid. When unset, prefer the
    // per-map default (set at setup, e.g. iron 256), else the 128 fallback.
    static const int env_batch = [] {
        const char* p = std::getenv("LORR_GUIDE_PAR_BATCH");
        int v = p != nullptr ? std::atoi(p) : 0;
        return v > 0 ? v : -1;
    }();
    int v = env_batch;
    if (v < 0) {
        v = guide_par_batch_map_default();
        if (v <= 0) v = 128;
    }
    v = std::max(1, std::min(v, 4096));
    return std::max(1, std::min(v, std::max(1, work_size)));
}

inline bool guide_par_dist_oracle_safe() {
    if (!DistOracle::enabled()) return true;

    const DistOracle::State& s = DistOracle::st();
    if (!s.ready) return true;

    // A read-only all-pairs artifact is safe to share across A* workers.
    if (s.ap != nullptr) return true;

    // The orz-sized exact-table tier mutates goal_tables/lru/lru_pos lazily and
    // returns raw table pointers that A* reads after goal_table() returns.
    // Parallel workers can otherwise invalidate each other's table pointers.
    if (s.walkable <= DistOracle::exact_table_limit()) return false;

    // The iron GPU/CPU-twin tier also mutates the same process-global cache.
    if (DistOracle::gpu_field_tier_active()) return false;

    // Above the exact-table limit with the GPU tier off, goal_table() returns
    // nullptr and A* falls back to Manhattan/ALT without mutating the cache.
    return true;
}

// LORR_GUIDE_PAR_NOLOCK (default OFF): drop the per-goal mutex around each
// worker astar on LARGE maps. The mutex exists to serialize the LAZY
// heuristic-table fill (get_heuristic) when two workers share a goal -- but
// that fill only runs in astar's SMALL-map branch (search.cpp: `ht` is read
// exclusively under `!is_large_map(env)`), and the planner gates this parallel
// build to is_large_map(env) (planner.cpp), where astar reads only the
// read-only DistOracle tiers (ap_row / alt_h landmark tables) or Manhattan and
// NEVER touches lns.heuristics[goal]. Holding the mutex ACROSS THE WHOLE astar
// call therefore only serializes same-bucket (goal & 1023) searches for
// nothing. Auto-guarded: even when the env is set, the lock is only skipped on
// large maps, so a hypothetical small-map caller keeps the fill serialized.
inline bool guide_par_nolock() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_GUIDE_PAR_NOLOCK");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// LORR_GUIDE_PAR_PROF (default OFF): one [GPARPROF] stderr line per episode
// splitting the guide-par build into pre-warm / parallel-search / serial-apply
// wall time plus the summed worker lock-wait, and reporting goal/bucket dedup
// over the work list. Measurement-only (never changes planning behavior).
inline bool guide_par_prof() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_GUIDE_PAR_PROF");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline const guide_astar_quantum::Control& guide_astar_quantum_control() {
    static const guide_astar_quantum::Control control(
        guide_astar_quantum::read_quantum_from_environment());
    return control;
}

// The single effective gate for the cell-based parallel guide A*. The banner
// must call this same function so a configured value cannot be reported active
// on an ineligible map or while the oriented guide search owns the route.
inline std::size_t guide_astar_quantum_expansion_limit(
        const SharedEnvironment* env) {
    const auto& control = guide_astar_quantum_control();
    if (!control.enabled() || env == nullptr || !is_large_map(env) ||
        OrientH::guide_search_enabled()) {
        return 0;
    }
    return control.expansion_quantum();
}

// Parallel build of guide paths for the agents flagged in `require`. Mirrors
// update_traj (flow.cpp) but with a per-thread MemoryPool and a deferred,
// single-threaded flow apply. Returns the number of agents (re)built.
inline int parallel_update_guide_paths(
        DefaultPlanner::TrajLNS& lns,
        const std::vector<bool>& require,
        TimePoint deadline,
        const std::vector<int>* preferred_order = nullptr) {
    SharedEnvironment* env = lns.env;
    const int n = env->num_of_agents;

    std::vector<int> work;
    work.reserve(n);
    if (preferred_order != nullptr) {
        for (int i : *preferred_order)
            if (i >= 0 && i < static_cast<int>(require.size()) && require[i])
                work.push_back(i);
    } else {
        for (int i = 0; i < n; ++i)
            if (i < static_cast<int>(require.size()) && require[i])
                work.push_back(i);
    }
    if (work.empty()) return 0;

    const int T = std::min<int>(guide_par_threads(),
                                static_cast<int>(work.size()));

    // Per-thread astar scratch, allocated once and reused across cycles.
    // FALSE-SHARING FIX: MemoryPool's header (nodes ptr + size/index/label) is
    // ~32B, so a contiguous vector packs 2+ pool headers per cache line while
    // generate_node does `index++` on EVERY expanded node -- adjacent worker
    // threads ping-pong that line millions of times per episode. Pad each pool
    // to its own 128B-aligned slot (2x64B: adjacent-line prefetcher pairs).
    struct alignas(128) PaddedPool { DefaultPlanner::MemoryPool pool; };
    static std::vector<PaddedPool> pools;
    static int pooled_threads = 0;
    static std::size_t pooled_cells = 0;
    if (pooled_threads < T || pooled_cells != env->map.size()) {
        pools.clear();
        pools.resize(T);
        for (int t = 0; t < T; ++t)
            pools[t].pool.init(static_cast<int>(env->map.size()));
        pooled_threads = T;
        pooled_cells = env->map.size();
    }

    // Per-agent results from one parallel batch.
    struct Res {
        bool ok = false;
        std::vector<int> traj;
        s_node node;
        std::optional<guide_astar_quantum::AttemptReceipt> attempt_receipt;
    };

    // Sequential flow apply (single-threaded; mutates lns.flow / dist2path).
    int built = 0;

    const bool prof = guide_par_prof();
    const auto& configured_quantum = guide_astar_quantum_control();
    const std::size_t effective_quantum =
        guide_astar_quantum_expansion_limit(env);
    const bool quantum_active = effective_quantum > 0;
    const auto* quantum_control =
        quantum_active ? &configured_quantum : nullptr;
    // Lock skip is auto-guarded to large maps (see guide_par_nolock docs): on
    // large maps astar never touches lns.heuristics[goal], so the per-goal
    // mutex protects nothing and only serializes same-bucket searches.
    const bool skip_lock = guide_par_nolock() && is_large_map(env);
    std::atomic<long long> lockwait_ns{0};
    // Prof-only: summed per-iteration worker time (astar + lock wait). The
    // parallel-phase wall minus busy/T_active exposes straggler idle at the
    // per-batch join barrier plus thread create/join overhead.
    std::atomic<long long> busy_ns{0};
    long long prewarm_us = 0, search_us = 0, apply_us = 0;
    // Prof-only: sum over batches of (parallel wall x active threads); the
    // denominator for worker utilization = busy_us / par_thread_us.
    long long par_thread_us = 0;
    int batches = 0;
    guide_astar_quantum::Totals attempt_totals;
    const auto pw0 = std::chrono::steady_clock::now();

    // RACE FIX: pre-create the heuristic-map entry for every goal SINGLE-THREADED
    // before the parallel phase. lns.heuristics is an unordered_map<int,
    // HeuristicTable>; distinct goals hash to distinct goal_locks() buckets, so the
    // worker-thread `lns.heuristics[goal]` operator[] inserts (search.cpp via the
    // astar arg below) raced on the shared map's bucket array / rehash ->
    // EXC_BAD_ACCESS, which manifests deterministically at ~4000+ agents (enough
    // distinct goals that a rehash lands mid concurrent-insert; <=3000 happened to
    // avoid it). After this pre-warm the workers only READ existing entries
    // (unordered_map element refs are rehash-stable), so the per-goal lock alone
    // suffices for the lazy table fill inside astar.
    for (const int k : work) (void)lns.heuristics[lns.tasks[k]];
    prewarm_us = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - pw0).count();

    const int batch_size = guide_par_batch_size(static_cast<int>(work.size()));
    for (std::size_t batch_begin = 0; batch_begin < work.size();
         batch_begin += static_cast<std::size_t>(batch_size)) {
        if (std::chrono::steady_clock::now() > deadline) break;
        const std::size_t batch_end = std::min<std::size_t>(
            work.size(), batch_begin + static_cast<std::size_t>(batch_size));
        const std::size_t batch_count = batch_end - batch_begin;
        const int active_threads = std::min<int>(T, static_cast<int>(batch_count));
        std::vector<Res> res(batch_count);

        std::atomic<std::size_t> next{0};
        auto worker = [&](int tid) {
            DefaultPlanner::MemoryPool& mem = pools[tid].pool;
            for (;;) {
                std::size_t local = next.fetch_add(1);
                if (local >= batch_count) break;
                if (std::chrono::steady_clock::now() > deadline) break;
                const std::size_t k = batch_begin + local;
                const int i = work[k];
                const auto it0 = prof ? std::chrono::steady_clock::now()
                                      : std::chrono::steady_clock::time_point();
                const int start = env->curr_states[i].location;
                const int goal = lns.tasks[i];
                // astar uses the prev traj as a reuse hint; give it a private
                // copy so threads never mutate lns.trajs during search.
                std::vector<int> traj = lns.trajs[i];
                s_node node;
                if (skip_lock) {
                    // Large-map astar reads only DistOracle/Manhattan --
                    // lns.heuristics[goal] is passed but never dereferenced
                    // (search.cpp small-map branch only). All entries exist
                    // (pre-warm above), so .at() is a pure concurrent read.
                    node = astar(env, lns.flow, lns.heuristics.at(goal), traj,
                                 mem, start, goal, &(lns.neighbors), &deadline,
                                 &DPFork::StaticGuide::base_flow_store(), i,
                                 env->curr_states[i].orientation,
                                 nullptr,
                                 quantum_control,
                                 prof ? &res[local].attempt_receipt : nullptr);
                } else {
                    std::mutex& gl = detail::goal_locks()[
                        static_cast<std::size_t>(goal) & 1023u];
                    const auto lw0 = prof ? std::chrono::steady_clock::now()
                                          : std::chrono::steady_clock::time_point();
                    std::lock_guard<std::mutex> lock(gl);
                    if (prof) {
                        lockwait_ns.fetch_add(
                            std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::steady_clock::now() - lw0).count(),
                            std::memory_order_relaxed);
                    }
                    node = astar(env, lns.flow, lns.heuristics[goal], traj, mem,
                                 start, goal, &(lns.neighbors), &deadline,
                                 &DPFork::StaticGuide::base_flow_store(), i,
                                 env->curr_states[i].orientation,
                                 nullptr,
                                 quantum_control,
                                 prof ? &res[local].attempt_receipt : nullptr);
                }
                if (prof) {
                    busy_ns.fetch_add(
                        std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now() - it0).count(),
                        std::memory_order_relaxed);
                }
                if (node.id != -1) {
                    res[local].ok = true;
                    res[local].traj = std::move(traj);
                    res[local].node = node;
                }
            }
        };

        const auto s0 = std::chrono::steady_clock::now();
        std::vector<std::thread> threads;
        threads.reserve(active_threads - 1);
        for (int t = 1; t < active_threads; ++t) threads.emplace_back(worker, t);
        worker(0);
        for (auto& th : threads) th.join();
        const auto s1 = std::chrono::steady_clock::now();

        for (std::size_t local = 0; local < batch_count; ++local) {
            if (res[local].attempt_receipt.has_value()) {
                attempt_totals = guide_astar_quantum::add_receipt(
                    attempt_totals, *res[local].attempt_receipt);
            }
            if (!res[local].ok) continue;
            const int i = work[batch_begin + local];
            std::vector<int> prev = lns.trajs[i];
            if (!lns.trajs[i].empty()) remove_traj(lns, i);
            lns.trajs[i] = std::move(res[local].traj);
            lns.goal_nodes[i] = res[local].node;
            add_traj(lns, i);
            if (lns.trajs[i] != prev) {
                if (lns.traj_dists[i].dist2path.size() > 8192)
                {
                    lns.traj_dists[i].dist2path.clear();
                    if (DPFork::TrajMetrics::enabled())
                        DPFork::TrajMetrics::store().record_dist2path_truncation();
                }
                update_dist_2_path(lns, i);
            }
            ++built;
        }
        if (prof) {
            const auto s2 = std::chrono::steady_clock::now();
            const long long bw =
                std::chrono::duration_cast<std::chrono::microseconds>(s1 - s0)
                    .count();
            search_us += bw;
            par_thread_us += bw * active_threads;
            apply_us += std::chrono::duration_cast<std::chrono::microseconds>(
                s2 - s1).count();
            ++batches;
        }
    }
    if (prof) {
        std::unordered_set<int> uniq_goal;
        std::unordered_set<int> uniq_bkt;
        uniq_goal.reserve(work.size());
        for (const int k : work) {
            uniq_goal.insert(lns.tasks[k]);
            uniq_bkt.insert(lns.tasks[k] & 1023);
        }
        std::fprintf(stderr,
            "[GPARPROF] tick=%d work=%zu uniq_goal=%zu uniq_bkt=%zu T=%d "
            "batch=%d batches=%d nolock=%d prewarm_us=%lld search_us=%lld "
            "apply_us=%lld lockwait_us=%lld busy_us=%lld par_thread_us=%lld "
            "built=%d quantum=%zu qactive=%d attempts=%zu completed=%zu "
            "qabort=%zu dabort=%zu nopath=%zu expanded=%zu generated=%zu\n",
            env->curr_timestep, work.size(), uniq_goal.size(), uniq_bkt.size(),
            T, batch_size, batches, skip_lock ? 1 : 0, prewarm_us, search_us,
            apply_us, lockwait_ns.load(std::memory_order_relaxed) / 1000,
            busy_ns.load(std::memory_order_relaxed) / 1000, par_thread_us,
            built, configured_quantum.expansion_quantum(),
            quantum_active ? 1 : 0, attempt_totals.started,
            attempt_totals.completed, attempt_totals.quantum_aborted,
            attempt_totals.deadline_aborted, attempt_totals.no_path,
            attempt_totals.expanded, attempt_totals.generated);
    }
    return built;
}

}  // namespace DPFork
