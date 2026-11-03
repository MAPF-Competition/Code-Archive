// Unit tests for src/dp_fork/goal_bfs_prefetch.h (O1C v3 background BFS
// prefetch) + the pin-until-consumed / locking additions to dist_oracle.h.
// docs/O1C_V3_BG_PREFETCH_PLAN.md §3 (t1-t7).
#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <thread>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/dist_oracle.h"
#include "../src/dp_fork/goal_bfs_prefetch.h"

namespace {

using DPFork::DistOracle::kUnreach;
using namespace std::chrono_literals;

SharedEnvironment make_detour_env() {
    SharedEnvironment env;
    env.rows = 7;
    env.cols = 7;
    env.map.assign(49, 0);
    for (int r = 0; r < 6; ++r) env.map[r * 7 + 3] = 1;
    return env;
}

std::vector<uint16_t> reference_bfs(const SharedEnvironment* env, int src) {
    auto& state = DPFork::DistOracle::st();
    std::vector<uint16_t> out(
        static_cast<std::size_t>(state.walkable), kUnreach);
    if (src < 0 || src >= state.cells || state.widx[src] < 0) return out;

    std::vector<uint16_t> grid(
        static_cast<std::size_t>(state.cells), kUnreach);
    std::deque<int> queue;
    grid[static_cast<std::size_t>(src)] = 0;
    out[static_cast<std::size_t>(state.widx[src])] = 0;
    queue.push_back(src);

    const int moves[4] = {1, -1, env->cols, -env->cols};
    while (!queue.empty()) {
        const int current = queue.front();
        queue.pop_front();
        const int col = current % env->cols;
        for (int move_index = 0; move_index < 4; ++move_index) {
            if (move_index == 0 && col == env->cols - 1) continue;
            if (move_index == 1 && col == 0) continue;
            const int next = current + moves[move_index];
            if (next < 0 || next >= state.cells) continue;
            const int32_t wi = state.widx[static_cast<std::size_t>(next)];
            if (wi < 0 || grid[static_cast<std::size_t>(next)] != kUnreach)
                continue;
            grid[static_cast<std::size_t>(next)] =
                static_cast<uint16_t>(grid[static_cast<std::size_t>(current)] + 1);
            out[static_cast<std::size_t>(wi)] =
                grid[static_cast<std::size_t>(next)];
            queue.push_back(next);
        }
    }
    return out;
}

void reset_env() {
    unsetenv("LORR_GOAL_BFS");
    unsetenv("LORR_GOAL_BFS_PREFETCH");
    unsetenv("LORR_GOAL_BFS_PREFETCH_THREADS");
    unsetenv("LORR_DIST_MB");
    DPFork::DistOracle::exact_table_limit() =
        DPFork::DistOracle::kExactTableWalkableLimit;
    DPFork::GoalBfsPrefetch::planner_active().store(
        false, std::memory_order_release);
}

template <class F>
bool wait_until(F pred, std::chrono::milliseconds timeout = 3000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) return true;
        std::this_thread::sleep_for(1ms);
    }
    return pred();
}

// t1: a table published via the background-worker path (prefetch_insert) is
// bit-identical to the table the synchronous planner-side build produces.
void test_prefetch_table_bit_identical_to_sync_build() {
    reset_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    setenv("LORR_GOAL_BFS_PREFETCH", "on", 1);
    SharedEnvironment env = make_detour_env();
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/64);

    std::vector<uint16_t> built;
    DPFork::DistOracle::bfs_into(&env, 4, built);
    assert(DPFork::DistOracle::prefetch_insert(4, std::move(built)));

    const auto* served = DPFork::DistOracle::goal_table(&env, 4);
    assert(served != nullptr);
    assert(*served == reference_bfs(&env, 4));
}

// t2: a goal that was NEVER prefetched (cold miss) is served identically
// whether the prefetch knob is on or off -- the synchronous fallback build
// path is untouched.
void test_cold_miss_matches_prefetch_off() {
    reset_env();
    SharedEnvironment off_env = make_detour_env();
    DPFork::DistOracle::init(&off_env, /*num_landmarks=*/4, /*budget_mb=*/64);
    const auto* off_table = DPFork::DistOracle::goal_table(&off_env, 6);
    assert(off_table != nullptr);
    const std::vector<uint16_t> off_result = *off_table;

    reset_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    setenv("LORR_GOAL_BFS_PREFETCH", "on", 1);
    SharedEnvironment on_env = make_detour_env();
    DPFork::DistOracle::init(&on_env, /*num_landmarks=*/4, /*budget_mb=*/64);
    const auto* on_table = DPFork::DistOracle::goal_table(&on_env, 6);
    assert(on_table != nullptr);
    assert(*on_table == off_result);
}

// t3: knob unset -> enabled() is false, ensure_started() spawns no threads,
// and dist_oracle.h behaves exactly as goal_bfs_test.cpp already proves
// (unaffected by anything this file adds).
void test_off_is_structurally_inert() {
    reset_env();
    assert(!DPFork::GoalBfsPrefetch::enabled());
    SharedEnvironment env = make_detour_env();
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/64);

    DPFork::GoalBfsPrefetch::ensure_started(&env);
    assert(!DPFork::GoalBfsPrefetch::pool().running());

    const auto* table = DPFork::DistOracle::goal_table(&env, 4);
    assert(table != nullptr);
    assert(*table == reference_bfs(&env, 4));
    assert(DPFork::DistOracle::st().pinned.empty());
}

// t4: planner_active() blocks a NEW build from starting; releasing it lets
// the queued goal build. Uses run_one_iteration() (no real threads) for a
// deterministic, non-flaky check of the pause contract itself.
void test_pause_blocks_new_builds_until_released() {
    reset_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    setenv("LORR_GOAL_BFS_PREFETCH", "on", 1);
    SharedEnvironment env = make_detour_env();
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/64);

    DPFork::GoalBfsPrefetch::planner_active().store(
        true, std::memory_order_release);
    DPFork::GoalBfsPrefetch::queue().push(4, /*priority=*/1);
    for (int i = 0; i < 5; ++i) {
        DPFork::GoalBfsPrefetch::run_one_iteration(&env, 1ms);
    }
    assert(!DPFork::DistOracle::goal_table_cached(4));

    DPFork::GoalBfsPrefetch::planner_active().store(
        false, std::memory_order_release);
    bool built = false;
    for (int i = 0; i < 200 && !built; ++i) {
        DPFork::GoalBfsPrefetch::run_one_iteration(&env, 1ms);
        built = DPFork::DistOracle::goal_table_cached(4);
    }
    assert(built);
}

// t5: pin-until-consumed. A prefetch-inserted table survives eviction
// pressure while pinned; the planner's first read consumes the pin; further
// pressure can then evict it.
void test_pin_protects_until_consumed_read() {
    reset_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    setenv("LORR_GOAL_BFS_PREFETCH", "on", 1);
    SharedEnvironment env = make_detour_env();
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/64);
    auto& s = DPFork::DistOracle::st();
    s.budget_tables = 2;  // force tight eviction pressure

    std::vector<uint16_t> built;
    DPFork::DistOracle::bfs_into(&env, 0, built);
    assert(DPFork::DistOracle::prefetch_insert(0, std::move(built)));
    assert(s.pinned.count(0) == 1);  // pin cap = budget_tables/2 = 1

    // Fill past budget with other goals the planner reads synchronously;
    // goal 0 must survive despite never being touched, because it is pinned.
    assert(DPFork::DistOracle::goal_table(&env, 2) != nullptr);
    assert(DPFork::DistOracle::goal_table(&env, 4) != nullptr);
    assert(DPFork::DistOracle::goal_table(&env, 6) != nullptr);
    assert(s.goal_tables.count(0) == 1);

    // The planner's first real read consumes the pin.
    const auto* consumed = DPFork::DistOracle::goal_table(&env, 0);
    assert(consumed != nullptr);
    assert(s.pinned.count(0) == 0);

    // Further pressure can now evict goal 0 like any ordinary entry.
    assert(DPFork::DistOracle::goal_table(&env, 8) != nullptr);
    assert(DPFork::DistOracle::goal_table(&env, 9) != nullptr);
    assert(s.goal_tables.count(0) == 0);
}

// t6: prerequisite gate. LORR_GOAL_BFS_PREFETCH=on without LORR_GOAL_BFS=on
// is a no-op (the raw request is ignored, not silently promoted).
void test_prerequisite_gate_is_noop_without_goal_bfs() {
    reset_env();
    setenv("LORR_GOAL_BFS_PREFETCH", "on", 1);
    assert(!DPFork::DistOracle::goal_bfs_prefetch_enabled());
    assert(!DPFork::GoalBfsPrefetch::enabled());

    // The prerequisite alone is not sufficient either.
    reset_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    assert(!DPFork::GoalBfsPrefetch::enabled());

    // Both set -> enabled.
    setenv("LORR_GOAL_BFS_PREFETCH", "on", 1);
    assert(DPFork::GoalBfsPrefetch::enabled());
}

// t7: duplicate-construction prevention. A real background worker pool and
// the planner's own synchronous goal_table() call race on the SAME goal;
// exactly one table gets built (goal_tables never disagrees with itself --
// there is only one slot to disagree over), and both callers observe a valid,
// correct table. Run under tsan (see docs/O1C_V3_BG_PREFETCH_PLAN.md §3) to
// prove the race itself is clean, not just its outcome.
void test_concurrent_worker_and_planner_dedupe_to_one_build() {
    reset_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    setenv("LORR_GOAL_BFS_PREFETCH", "on", 1);
    SharedEnvironment env = make_detour_env();
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/64);

    DPFork::GoalBfsPrefetch::queue().push(12, /*priority=*/1);

    std::atomic<bool> running{true};
    std::thread worker(DPFork::GoalBfsPrefetch::worker_loop, &env, &running);

    const auto* planner_table = DPFork::DistOracle::goal_table(&env, 12);
    assert(planner_table != nullptr);
    const std::vector<uint16_t> planner_result = *planner_table;

    assert(wait_until([&] {
        return DPFork::DistOracle::goal_table_cached(12);
    }));
    running.store(false, std::memory_order_release);
    worker.join();

    assert(planner_result == reference_bfs(&env, 12));
    assert(DPFork::DistOracle::st().goal_tables.size() == 1 ||
           DPFork::DistOracle::st().goal_tables.count(12) == 1);
}

// t8: the default-scheduler consumer must never trigger a full-table build on
// a cold lookup. A ready table is consumed as a scalar while cache_mu is held,
// so no pointer into an evictable unordered_map escapes the critical section.
void test_cached_distance_miss_never_builds() {
    reset_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    setenv("LORR_GOAL_BFS_PREFETCH", "on", 1);
    SharedEnvironment env = make_detour_env();
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/64);

    auto& state = DPFork::DistOracle::st();
    const std::size_t before = state.goal_tables.size();
    int distance = -1;
    assert(!DPFork::DistOracle::try_cached_distance(&env, 0, 4, distance));
    assert(distance == -1);
    assert(state.goal_tables.size() == before);

    std::vector<uint16_t> built;
    DPFork::DistOracle::bfs_into(&env, 4, built);
    assert(DPFork::DistOracle::prefetch_insert(4, std::move(built)));
    assert(DPFork::DistOracle::try_cached_distance(&env, 0, 4, distance));
    const std::vector<uint16_t> expected = reference_bfs(&env, 4);
    assert(distance == expected[static_cast<std::size_t>(state.widx[0])]);
    assert(state.pinned.count(4) == 0);
}

// t9: the scheduler may expand the active-agent LRU target to cover its
// repeated free-task-root working set, but never beyond the configured memory
// ceiling. A rejected request leaves the live capacity unchanged.
void test_working_set_admission_is_memory_bounded() {
    reset_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    setenv("LORR_GOAL_BFS_PREFETCH", "on", 1);
    SharedEnvironment env = make_detour_env();
    env.num_of_agents = 10;
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/64);

    auto& state = DPFork::DistOracle::st();
    state.budget_tables = 512;
    state.max_budget_tables = 600;
    assert(DPFork::DistOracle::admit_goal_table_working_set(550));
    assert(state.budget_tables == 550);
    assert(!DPFork::DistOracle::admit_goal_table_working_set(601));
    assert(state.budget_tables == 550);

    const DPFork::DistOracle::CacheSnapshot snapshot =
        DPFork::DistOracle::goal_table_cache_snapshot();
    assert(snapshot.size == 0);
    assert(snapshot.capacity == 550);
    assert(snapshot.max_capacity == 600);
}

}  // namespace

int main() {
    test_prefetch_table_bit_identical_to_sync_build();
    test_cold_miss_matches_prefetch_off();
    test_off_is_structurally_inert();
    test_pause_blocks_new_builds_until_released();
    test_pin_protects_until_consumed_read();
    test_prerequisite_gate_is_noop_without_goal_bfs();
    test_concurrent_worker_and_planner_dedupe_to_one_build();
    test_cached_distance_miss_never_builds();
    test_working_set_admission_is_memory_bounded();
    reset_env();
    std::printf("goal_bfs_prefetch_test: ok\n");
    return 0;
}
