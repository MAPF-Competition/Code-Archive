#include "../src/dp_fork/preopen_candidate_index.h"

using dp_fork::preopen::SpatialCandidateIndex;

static std::vector<std::pair<double, int>> brute_spatial_candidates(
    int cols, int agent_loc, int limit, const std::vector<int>& tasks,
    const std::vector<int>& pickups, bool add_nonnegative_detour) {
    std::vector<std::pair<double, int>> ranked;
    ranked.reserve(tasks.size());
    const int agent_x = agent_loc % cols;
    const int agent_y = agent_loc / cols;
    for (std::size_t i = 0; i < tasks.size(); ++i) {
        const int pickup_x = pickups[i] % cols;
        const int pickup_y = pickups[i] / cols;
        double cost = std::abs(agent_x - pickup_x) +
                      std::abs(agent_y - pickup_y);
        if (add_nonnegative_detour) cost += (tasks[i] % 7) * 3;
        ranked.emplace_back(cost, tasks[i]);
    }
    std::sort(ranked.begin(), ranked.end());
    if (static_cast<int>(ranked.size()) > limit) ranked.resize(limit);
    return ranked;
}

static void test_spatial_candidates_match_dense_top_k_with_pruning() {
    constexpr int rows = 256;
    constexpr int cols = 256;
    constexpr int limit = 16;
    std::vector<int> tasks;
    std::vector<int> pickups;
    for (int y = 0; y < rows; y += 4) {
        for (int x = 0; x < cols; x += 4) {
            tasks.push_back(20000 - static_cast<int>(tasks.size()));
            pickups.push_back(L(cols, x, y));
        }
    }

    const int agent_loc = L(cols, 128, 128);
    const SpatialCandidateIndex index(rows, cols, tasks, pickups);
    const auto result = index.nearest(agent_loc, limit,
        [cols, agent_loc](int, int pickup) {
            return static_cast<double>(
                std::abs(agent_loc % cols - pickup % cols) +
                std::abs(agent_loc / cols - pickup / cols));
        });
    const auto expected = brute_spatial_candidates(
        cols, agent_loc, limit, tasks, pickups, false);

    assert(result.candidates == expected &&
           "spatial lower-bound pruning must return the exact same top-K and "
           "stable task-id tie-break as a dense scan");
    assert(result.evaluated_tasks < tasks.size() / 4 &&
           "the large uniform fixture must evaluate less than one quarter of "
           "the dense agent-task edges");
}

static void test_spatial_pruning_accepts_nonnegative_exact_detours() {
    constexpr int rows = 128;
    constexpr int cols = 128;
    constexpr int limit = 12;
    std::vector<int> tasks;
    std::vector<int> pickups;
    for (int y = 0; y < rows; y += 8) {
        for (int x = 0; x < cols; x += 8) {
            tasks.push_back(1000 + static_cast<int>(tasks.size()));
            pickups.push_back(L(cols, x, y));
        }
    }

    const int agent_loc = L(cols, 3, 5);
    const SpatialCandidateIndex index(rows, cols, tasks, pickups);
    const auto result = index.nearest(agent_loc, limit,
        [cols, agent_loc](int task, int pickup) {
            const double manhattan =
                std::abs(agent_loc % cols - pickup % cols) +
                std::abs(agent_loc / cols - pickup / cols);
            return manhattan + (task % 7) * 3;
        });
    const auto expected = brute_spatial_candidates(
        cols, agent_loc, limit, tasks, pickups, true);

    assert(result.candidates == expected &&
           "Manhattan bucket bounds remain sound when the real cost adds a "
           "nonnegative obstacle detour");
    assert(result.evaluated_tasks < tasks.size() &&
           "a corner query must stop before evaluating the full task pool");
}
