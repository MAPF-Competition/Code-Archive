#include "lorr_lib/Assignment.h"

#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace lorr {

std::vector<int> GreedySolver::solve(
    const std::vector<AgentRef>& agents,
    const std::vector<TaskRef>& tasks,
    const std::vector<std::vector<int>>& candidates,
    CostMatrix& cm,
    int /*time_limit_ms*/) {

    // Index tasks by id for O(1) lookup
    std::unordered_map<int, const TaskRef*> task_by_id;
    for (const auto& t : tasks) task_by_id[t.task_id] = &t;

    std::vector<int> assignment(agents.size(), -1);
    std::unordered_set<int> claimed;

    // Sort agents by best available cost ascending — agents with tighter
    // windows get priority picking.
    std::vector<int> agent_order(agents.size());
    for (size_t i = 0; i < agents.size(); ++i) agent_order[i] = (int)i;

    for (int a_idx : agent_order) {
        const auto& a = agents[a_idx];
        int best_id = -1;
        float best_cost = std::numeric_limits<float>::infinity();
        for (int tid : candidates[a_idx]) {
            if (claimed.count(tid)) continue;
            auto it = task_by_id.find(tid);
            if (it == task_by_id.end()) continue;
            float c = cm.cost(a, *it->second);
            if (c < best_cost) {
                best_cost = c;
                best_id = tid;
            }
        }
        if (best_id >= 0) {
            assignment[a_idx] = best_id;
            claimed.insert(best_id);
        }
    }
    return assignment;
}

}  // namespace lorr
