#include "lorr_lib/LNSRepair.h"
#include <cstddef>

#include <algorithm>
#include <chrono>
#include <limits>
#include <random>
#include <unordered_map>
#include <unordered_set>

namespace lorr {

LNSRepair::LNSRepair() : cfg_() {}
LNSRepair::LNSRepair(const Config& cfg) : cfg_(cfg) {}

static float total_cost(
    const std::vector<int>& assignment,
    const std::vector<AgentRef>& agents,
    const std::unordered_map<int, const TaskRef*>& task_by_id,
    CostMatrix& cm) {
    float sum = 0;
    for (size_t i = 0; i < agents.size(); ++i) {
        int tid = assignment[i];
        if (tid < 0) continue;
        auto it = task_by_id.find(tid);
        if (it == task_by_id.end()) continue;
        sum += cm.cost(agents[i], *it->second);
    }
    return sum;
}

std::vector<int> LNSRepair::improve(
    const std::vector<int>& initial_assignment,
    const std::vector<AgentRef>& agents,
    const std::vector<TaskRef>& tasks,
    const std::vector<std::vector<int>>& candidates,
    CostMatrix& cm,
    int time_limit_ms) {

    auto t0 = std::chrono::steady_clock::now();
    auto deadline = t0 + std::chrono::milliseconds(time_limit_ms);

    std::unordered_map<int, const TaskRef*> task_by_id;
    for (const auto& t : tasks) task_by_id[t.task_id] = &t;

    std::vector<int> best = initial_assignment;
    if ((int)best.size() < (int)agents.size()) best.resize(agents.size(), -1);
    float best_cost = total_cost(best, agents, task_by_id, cm);

    std::mt19937 rng(cfg_.seed);
    int n = (int)agents.size();
    int destroy_count = std::max(1, (int)(cfg_.destroy_frac * n));

    for (int iter = 0; iter < cfg_.max_iterations; ++iter) {
        if (std::chrono::steady_clock::now() > deadline) break;

        // Score agents by their current cost; pick worst `destroy_count`.
        std::vector<std::pair<float, int>> cost_idx;
        for (int i = 0; i < n; ++i) {
            int tid = best[i];
            float c = 0;
            if (tid >= 0) {
                auto it = task_by_id.find(tid);
                if (it != task_by_id.end()) c = cm.cost(agents[i], *it->second);
            }
            cost_idx.push_back({c, i});
        }
        std::partial_sort(cost_idx.begin(), cost_idx.begin() + destroy_count, cost_idx.end(),
                          [](auto& a, auto& b) { return a.first > b.first; });
        std::vector<int> destroyed;
        destroyed.reserve(destroy_count);
        for (int i = 0; i < destroy_count; ++i) destroyed.push_back(cost_idx[i].second);

        // Repair: build candidate assignment, removing destroyed agents first.
        std::vector<int> candidate_assign = best;
        std::unordered_set<int> claimed;
        for (int i = 0; i < n; ++i) {
            if (std::find(destroyed.begin(), destroyed.end(), i) != destroyed.end()) {
                candidate_assign[i] = -1;
                continue;
            }
            if (candidate_assign[i] >= 0) claimed.insert(candidate_assign[i]);
        }

        // Greedy repair for each destroyed agent (in random order for diversity)
        std::shuffle(destroyed.begin(), destroyed.end(), rng);
        for (int ai : destroyed) {
            const auto& a = agents[ai];
            int best_tid = -1;
            float best_c = std::numeric_limits<float>::infinity();
            for (int tid : candidates[ai]) {
                if (claimed.count(tid)) continue;
                auto it = task_by_id.find(tid);
                if (it == task_by_id.end()) continue;
                float c = cm.cost(a, *it->second);
                if (c < best_c) { best_c = c; best_tid = tid; }
            }
            if (best_tid >= 0) {
                candidate_assign[ai] = best_tid;
                claimed.insert(best_tid);
            }
        }

        float new_cost = total_cost(candidate_assign, agents, task_by_id, cm);
        if (new_cost < best_cost) {
            best = candidate_assign;
            best_cost = new_cost;
        }
    }
    return best;
}

}  // namespace lorr
