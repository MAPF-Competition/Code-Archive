#pragma once

#include <algorithm>
#include <numeric>
#include <vector>

namespace DPFork::GuideOrder {

struct Agent {
    bool require_rebuild;
    bool has_real_task;
    bool has_guide_path;
    double priority;
};

inline std::vector<int> rank_agents(const std::vector<Agent>& agents) {
    std::vector<int> order;
    order.reserve(agents.size());
    for (int i = 0; i < static_cast<int>(agents.size()); ++i) {
        if (agents[i].require_rebuild) order.push_back(i);
    }
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        const Agent& lhs = agents[a];
        const Agent& rhs = agents[b];
        if (lhs.has_real_task != rhs.has_real_task) {
            return lhs.has_real_task;
        }
        if (lhs.has_guide_path != rhs.has_guide_path) {
            return !lhs.has_guide_path;
        }
        if (lhs.priority != rhs.priority) {
            return lhs.priority > rhs.priority;
        }
        return a < b;
    });
    return order;
}

}  // namespace DPFork::GuideOrder
