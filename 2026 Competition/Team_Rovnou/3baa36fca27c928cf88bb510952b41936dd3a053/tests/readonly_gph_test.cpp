// Contract test for the read-only rollout-heuristic seam (readonly_h.h).
//
// Parallel restart racing previously made shared lazy caches "safe" by
// EAGER-DRAINING them (dist_seal.h). On orz (~1M cells, 1800 agents) that
// drain is a measured catastrophe: RSS 2.0 -> 16.3 GB and ~0.5 s/episode,
// which starved every deadline-polled subsystem and collapsed throughput to
// zero. The replacement contract, tested here:
//
//   1. HReadonly is OFF by default and never changes behavior when off.
//   2. Under HReadonly::Guard, probe_dist_2_path is a PURE READ: a labeled
//      cache hit returns exactly the lazy path's value; a miss reports
//      hit=false and inserts NOTHING (no size change, no frontier drain).
//   3. Stale-label and cost==MAX entries are treated as misses (matching
//      get_source_2_path's fast-path predicate).
//   4. The flag is thread-local: a worker's guard never leaks to another
//      thread (the main planning thread keeps its lazy semantics).
#include <cassert>
#include <cstdio>
#include <thread>

#include "SharedEnv.h"
#include "Types.h"
#include "heuristics.h"
#include "readonly_h.h"

namespace {

SharedEnvironment make_corridor_env() {
    SharedEnvironment env;
    env.rows = 3;
    env.cols = 7;
    env.map.assign(21, 0);  // fully walkable 3x7
    env.num_of_agents = 1;
    env.curr_states = {State(7, 0, 0)};   // row 1, col 0
    env.start_states = env.curr_states;
    env.system_states = env.curr_states;
    env.goal_locations = {{{13, 0}}};     // row 1, col 6
    return env;
}

void test_default_off() {
    assert(!DPFork::HReadonly::enabled());
    {
        DPFork::HReadonly::Guard guard;
        assert(DPFork::HReadonly::enabled());
    }
    assert(!DPFork::HReadonly::enabled());
}

void test_probe_hit_matches_lazy_value() {
    SharedEnvironment env = make_corridor_env();
    DefaultPlanner::init_neighbor(&env);
    DefaultPlanner::Neighbors neighbors = DefaultPlanner::global_neighbors;
    DefaultPlanner::Dist2Path dp;

    DefaultPlanner::Traj path = {7, 8, 9, 10, 11, 12, 13};
    DefaultPlanner::init_dist_2_path(dp, &env, path);

    // Lazy-fill one off-path cell (row 0, col 2 = cell 2).
    const int lazy_value =
        DefaultPlanner::get_dist_2_path(dp, &env, 2, &neighbors);
    const std::size_t filled_size = dp.dist2path.size();

    DPFork::HReadonly::Guard guard;
    const DPFork::HReadonly::Probe cached =
        DPFork::HReadonly::probe_dist_2_path(dp, 2);
    assert(cached.hit);
    assert(cached.value == lazy_value);
    assert(dp.dist2path.size() == filled_size);  // pure read
}

void test_probe_miss_inserts_nothing() {
    SharedEnvironment env = make_corridor_env();
    DefaultPlanner::init_neighbor(&env);
    DefaultPlanner::Neighbors neighbors = DefaultPlanner::global_neighbors;
    DefaultPlanner::Dist2Path dp;

    DefaultPlanner::Traj path = {7, 8, 9};
    DefaultPlanner::init_dist_2_path(dp, &env, path);
    const std::size_t seeded_size = dp.dist2path.size();
    const std::size_t seeded_open = dp.open.size();

    DPFork::HReadonly::Guard guard;
    // Far cell (row 2, col 6 = cell 20) was never filled.
    const DPFork::HReadonly::Probe miss =
        DPFork::HReadonly::probe_dist_2_path(dp, 20);
    assert(!miss.hit);
    assert(dp.dist2path.size() == seeded_size);  // no insert
    assert(dp.open.size() == seeded_open);       // no frontier drain
}

void test_stale_label_and_max_cost_are_misses() {
    SharedEnvironment env = make_corridor_env();
    DefaultPlanner::init_neighbor(&env);
    DefaultPlanner::Neighbors neighbors = DefaultPlanner::global_neighbors;
    DefaultPlanner::Dist2Path dp;

    DefaultPlanner::Traj first_path = {7, 8, 9, 10, 11, 12, 13};
    DefaultPlanner::init_dist_2_path(dp, &env, first_path);
    (void)DefaultPlanner::get_dist_2_path(dp, &env, 2, &neighbors);

    // Re-init bumps dp.label; the cell-2 entry is now STALE.
    DefaultPlanner::Traj second_path = {7, 8, 9};
    DefaultPlanner::init_dist_2_path(dp, &env, second_path);

    DPFork::HReadonly::Guard guard;
    const DPFork::HReadonly::Probe stale =
        DPFork::HReadonly::probe_dist_2_path(dp, 2);
    assert(!stale.hit);

    // A current-label entry whose cost is MAX_TIMESTEP (init marker of an
    // unreached frontier cell) must also read as a miss.
    DefaultPlanner::d2p sentinel(dp.label, 20, MAX_TIMESTEP, 0);
    dp.dist2path.insert_or_assign(20, sentinel);
    const DPFork::HReadonly::Probe unreached =
        DPFork::HReadonly::probe_dist_2_path(dp, 20);
    assert(!unreached.hit);
}

void test_flag_is_thread_local() {
    DPFork::HReadonly::Guard guard;  // main thread: ON
    bool worker_saw_flag = true;
    std::thread worker([&] { worker_saw_flag = DPFork::HReadonly::enabled(); });
    worker.join();
    assert(!worker_saw_flag);            // never leaked into the worker
    assert(DPFork::HReadonly::enabled());  // main thread still ON
}

}  // namespace

int main() {
    test_default_off();
    test_probe_hit_matches_lazy_value();
    test_probe_miss_inserts_nothing();
    test_stale_label_and_max_cost_are_misses();
    test_flag_is_thread_local();
    std::printf("readonly_gph_test: ok\n");
    return 0;
}
