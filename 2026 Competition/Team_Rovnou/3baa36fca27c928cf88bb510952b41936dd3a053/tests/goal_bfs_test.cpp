#include <cassert>
#include <cstdlib>
#include <deque>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/dist_oracle.h"

namespace {

using DPFork::DistOracle::kUnreach;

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

void reset_goal_bfs_env() {
    unsetenv("LORR_GOAL_BFS");
    unsetenv("LORR_DIST_MB");
    DPFork::DistOracle::exact_table_limit() =
        DPFork::DistOracle::kExactTableWalkableLimit;
}

void test_goal_bfs_off_keeps_lazy_on_demand_oracle() {
    reset_goal_bfs_env();
    SharedEnvironment env = make_detour_env();
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/64);

    const auto* goal4 = DPFork::DistOracle::goal_table(&env, 4);

    assert(goal4 != nullptr);
    assert(*goal4 == reference_bfs(&env, 4));
    assert(DPFork::DistOracle::st().goal_tables.count(4) == 1);
}

void test_goal_bfs_off_keeps_dist_budget() {
    reset_goal_bfs_env();
    SharedEnvironment env = make_detour_env();
    env.num_of_agents = 1200;
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/0);

    assert(DPFork::DistOracle::st().budget_tables == 1);
}

void test_goal_bfs_lazy_builds_exact_table() {
    reset_goal_bfs_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    SharedEnvironment env = make_detour_env();
    env.num_of_agents = 1200;
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/64);

    const auto* goal4 = DPFork::DistOracle::goal_table(&env, 4);
    assert(goal4 != nullptr);
    assert(*goal4 == reference_bfs(&env, 4));
    assert(DPFork::DistOracle::st().goal_tables.size() == 1);
    assert(DPFork::DistOracle::table_lookup(goal4, 2) == 14);
    assert(DPFork::DistOracle::manhattan(&env, 2, 4) == 2);
}

void test_goal_bfs_interleaved_lazy_build_makes_partial_progress() {
    reset_goal_bfs_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    SharedEnvironment env = make_detour_env();
    env.num_of_agents = 1200;
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/0);

    const std::vector<int> backlog = {4, 2, 6, 8};
    int processed = 0;
    if (DPFork::DistOracle::goal_table(&env, backlog.front()) != nullptr) {
        ++processed;
    }

    assert(processed > 0);
    assert(DPFork::DistOracle::st().goal_tables.size() == 1);
    assert(DPFork::DistOracle::st().goal_tables.count(4) == 1);
}

void test_goal_bfs_lru_target_tracks_active_agents() {
    reset_goal_bfs_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    SharedEnvironment env = make_detour_env();
    env.num_of_agents = 1200;
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/0);

    assert(DPFork::DistOracle::goal_bfs_lru_target_tables(&env) == 1800);
    assert(DPFork::DistOracle::st().budget_tables == 1800);
}

void test_goal_bfs_lru_holds_active_goal_set() {
    reset_goal_bfs_env();
    setenv("LORR_GOAL_BFS", "on", 1);
    SharedEnvironment env = make_detour_env();
    env.num_of_agents = 4;
    DPFork::DistOracle::init(&env, /*num_landmarks=*/4, /*budget_mb=*/0);

    const std::vector<int> active_goals = {0, 2, 4, 6};
    for (const int goal : active_goals) {
        assert(DPFork::DistOracle::goal_table(&env, goal) != nullptr);
    }

    assert(DPFork::DistOracle::st().budget_tables >= active_goals.size());
    assert(DPFork::DistOracle::st().goal_tables.size() ==
           active_goals.size());
    for (const int goal : active_goals) {
        assert(DPFork::DistOracle::st().goal_tables.count(goal) == 1);
    }
}

}  // namespace

int main() {
    test_goal_bfs_off_keeps_lazy_on_demand_oracle();
    test_goal_bfs_off_keeps_dist_budget();
    test_goal_bfs_lazy_builds_exact_table();
    test_goal_bfs_interleaved_lazy_build_makes_partial_progress();
    test_goal_bfs_lru_target_tracks_active_agents();
    test_goal_bfs_lru_holds_active_goal_set();
    reset_goal_bfs_env();
    return 0;
}
