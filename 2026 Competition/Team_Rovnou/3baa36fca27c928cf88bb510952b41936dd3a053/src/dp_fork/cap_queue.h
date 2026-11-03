#pragma once

#include <unordered_set>

namespace DPFork {
namespace CapQueue {

inline int prune_static_capped_free_agents(std::unordered_set<int>& free_agents,
                                           int cap,
                                           bool dynamic_cap_enabled) {
    if (dynamic_cap_enabled || cap <= 0) return 0;

    int removed = 0;
    for (auto it = free_agents.begin(); it != free_agents.end();) {
        if (*it >= 0 && *it >= cap) {
            it = free_agents.erase(it);
            ++removed;
        } else {
            ++it;
        }
    }
    return removed;
}

}  // namespace CapQueue
}  // namespace DPFork
