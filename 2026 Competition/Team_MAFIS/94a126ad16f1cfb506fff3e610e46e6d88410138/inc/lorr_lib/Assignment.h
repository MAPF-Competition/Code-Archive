#pragma once

#include <vector>

#include "lorr_lib/CostMatrix.h"
#include "lorr_lib/TaskRef.h"

namespace lorr {

class AssignmentSolver {
public:
    virtual ~AssignmentSolver() = default;
    // For each agent in `agents`, returns the assigned task_id (or -1 if none).
    // `candidates[i]` is the list of task_ids agent i can be assigned to.
    virtual std::vector<int> solve(
        const std::vector<AgentRef>& agents,
        const std::vector<TaskRef>& tasks,
        const std::vector<std::vector<int>>& candidates,
        CostMatrix& cm,
        int time_limit_ms) = 0;
};

// Greedy: each agent picks its lowest-cost available candidate. O(n·k).
class GreedySolver : public AssignmentSolver {
public:
    std::vector<int> solve(
        const std::vector<AgentRef>& agents,
        const std::vector<TaskRef>& tasks,
        const std::vector<std::vector<int>>& candidates,
        CostMatrix& cm,
        int time_limit_ms) override;
};

// Hungarian on dense pruned matrix. O(n³). Use for n < 500.
class HungarianSolver : public AssignmentSolver {
public:
    std::vector<int> solve(
        const std::vector<AgentRef>& agents,
        const std::vector<TaskRef>& tasks,
        const std::vector<std::vector<int>>& candidates,
        CostMatrix& cm,
        int time_limit_ms) override;
};

// Successive-shortest-path min-cost flow on sparse candidate graph. Use for 500 ≤ n < 5000.
class MinCostFlowSolver : public AssignmentSolver {
public:
    std::vector<int> solve(
        const std::vector<AgentRef>& agents,
        const std::vector<TaskRef>& tasks,
        const std::vector<std::vector<int>>& candidates,
        CostMatrix& cm,
        int time_limit_ms) override;
};

}  // namespace lorr
