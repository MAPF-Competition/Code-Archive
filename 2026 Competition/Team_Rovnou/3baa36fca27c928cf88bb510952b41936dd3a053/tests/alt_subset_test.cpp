#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <utility>
#include <vector>

#include "../src/dp_fork/alt_subset.h"

static void test_subset_bound_never_exceeds_full_bound() {
    const std::vector<uint16_t> from = {0, 10, 3, 5, 7};
    const std::vector<uint16_t> goal = {6, 1, 3, 11, 2};

    const DPFork::AltSubset::Subset subset =
        DPFork::AltSubset::select_top(from, goal, 3);

    assert(subset.count == 3);
    assert(subset.idx[0] == 1);  // diff 9
    assert(subset.idx[1] == 0);  // diff 6, lower index wins ties
    assert(subset.idx[2] == 3);  // diff 6

    const int subset_bound =
        DPFork::AltSubset::bound(from, goal, subset);
    const int full_bound = DPFork::AltSubset::full_bound(from, goal);
    const int true_distance = 12;

    assert(subset_bound == 9);
    assert(subset_bound <= full_bound);
    assert(full_bound <= true_distance);
}

static void test_clamps_subset_size_to_landmark_count() {
    const std::vector<uint16_t> from = {1, 2, 3};
    const std::vector<uint16_t> goal = {3, 8, 2};

    const DPFork::AltSubset::Subset subset =
        DPFork::AltSubset::select_top(from, goal, 8);

    assert(subset.count == 3);
    assert(subset.idx[0] == 1);
    assert(subset.idx[1] == 0);
    assert(subset.idx[2] == 2);
}

static void test_ignores_unreachable_landmark_rows() {
    const std::vector<uint16_t> from = {
        DPFork::AltSubset::kUnreach,
        9,
        4,
    };
    const std::vector<uint16_t> goal = {
        1,
        DPFork::AltSubset::kUnreach,
        10,
    };

    const DPFork::AltSubset::Subset subset =
        DPFork::AltSubset::select_top(from, goal, 8);

    assert(subset.count == 1);
    assert(subset.idx[0] == 2);
    assert(DPFork::AltSubset::bound(from, goal, subset) == 6);
    assert(DPFork::AltSubset::full_bound(from, goal) == 6);
}

static void test_cache_reselects_only_on_goal_change() {
    DPFork::AltSubset::AgentGoalCache cache(2);
    const std::vector<uint16_t> from_a = {0, 10, 3, 5};
    const std::vector<uint16_t> from_b = {9, 9, 0, 0};
    const std::vector<uint16_t> goal_1 = {6, 1, 3, 11};
    const std::vector<uint16_t> goal_2 = {2, 12, 8, 1};

    const DPFork::AltSubset::Subset& first =
        cache.ensure(1, 100, 77, from_a, goal_1, 2);
    assert(first.count == 2);
    assert(cache.selection_count(1) == 1);

    const DPFork::AltSubset::Subset& same_goal =
        cache.ensure(1, 200, 77, from_b, goal_1, 2);
    assert(cache.selection_count(1) == 1);
    assert(same_goal.idx[0] == first.idx[0]);

    const DPFork::AltSubset::Subset& new_goal =
        cache.ensure(1, 200, 88, from_b, goal_2, 2);
    assert(new_goal.count == 2);
    assert(cache.selection_count(1) == 2);
}

static void test_cache_selects_from_landmark_tables() {
    DPFork::AltSubset::AgentGoalCache cache(1);
    const std::vector<std::vector<uint16_t>> tables = {
        {0, 4, 9, 2},
        {3, 7, 1, 8},
        {5, 5, 5, 5},
    };

    const DPFork::AltSubset::Subset& first =
        cache.ensure_from_tables(0, 0, 2, tables, 0, 2, 2);
    assert(first.count == 2);
    assert(first.idx[0] == 0);  // diff 9
    assert(first.idx[1] == 1);  // diff 2
    assert(cache.selection_count(0) == 1);
    assert(DPFork::AltSubset::bound_from_tables(tables, 3, 2, first) == 7);

    const DPFork::AltSubset::Subset& same_goal =
        cache.ensure_from_tables(0, 3, 2, tables, 3, 2, 2);
    assert(cache.selection_count(0) == 1);
    assert(same_goal.idx[0] == first.idx[0]);

    (void)cache.ensure_from_tables(0, 3, 1, tables, 3, 1, 2);
    assert(cache.selection_count(0) == 2);
}

static std::vector<uint16_t> bfs8(int src) {
    constexpr int rows = 8;
    constexpr int cols = 8;
    std::vector<uint16_t> dist(rows * cols, DPFork::AltSubset::kUnreach);
    std::deque<int> q;
    dist[static_cast<std::size_t>(src)] = 0;
    q.push_back(src);
    const int moves[4] = {1, -1, cols, -cols};
    while (!q.empty()) {
        const int cur = q.front();
        q.pop_front();
        const int col = cur % cols;
        for (int m = 0; m < 4; ++m) {
            if (m == 0 && col == cols - 1) continue;
            if (m == 1 && col == 0) continue;
            const int next = cur + moves[m];
            if (next < 0 || next >= rows * cols) continue;
            if (dist[static_cast<std::size_t>(next)] !=
                DPFork::AltSubset::kUnreach) {
                continue;
            }
            dist[static_cast<std::size_t>(next)] =
                static_cast<uint16_t>(dist[static_cast<std::size_t>(cur)] + 1);
            q.push_back(next);
        }
    }
    return dist;
}

static int manhattan8(int a, int b) {
    return std::abs(a / 8 - b / 8) + std::abs(a % 8 - b % 8);
}

static void test_subset_admissible_on_exact_8x8_grid() {
    const std::vector<int> landmarks = {0, 7, 56, 63, 9, 14, 49, 54};
    std::vector<std::vector<uint16_t>> tables;
    for (int lm : landmarks) {
        tables.push_back(bfs8(lm));
    }

    for (int from = 0; from < 64; ++from) {
        for (int goal = 0; goal < 64; ++goal) {
            const DPFork::AltSubset::Subset subset =
                DPFork::AltSubset::select_top_from_tables(
                    tables, from, goal, 3);
            const int subset_bound =
                DPFork::AltSubset::bound_from_tables(
                    tables, from, goal, subset);
            int full_bound = 0;
            for (const auto& table : tables) {
                const int d = std::abs(
                    static_cast<int>(table[static_cast<std::size_t>(from)]) -
                    static_cast<int>(table[static_cast<std::size_t>(goal)]));
                if (d > full_bound) full_bound = d;
            }
            const int true_distance = manhattan8(from, goal);
            assert(subset_bound <= full_bound);
            assert(full_bound <= true_distance);
        }
    }
}

int main() {
    test_subset_bound_never_exceeds_full_bound();
    test_clamps_subset_size_to_landmark_count();
    test_ignores_unreachable_landmark_rows();
    test_cache_reselects_only_on_goal_change();
    test_cache_selects_from_landmark_tables();
    test_subset_admissible_on_exact_8x8_grid();
    return 0;
}
