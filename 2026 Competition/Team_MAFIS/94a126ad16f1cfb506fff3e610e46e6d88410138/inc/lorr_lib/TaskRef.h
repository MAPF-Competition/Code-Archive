#pragma once

#include <vector>

namespace lorr {

// Snapshot of a task at plan-time. Multi-errand tasks have a sequence of
// errand cells; first_errand_cell is the pickup point (used by CandidatePruner).
struct TaskRef {
    int task_id = -1;
    int first_errand_cell = -1;
    int num_errands = 0;
    std::vector<int> errand_cells;  // full sequence: pickup -> ... -> dropoff
};

// Snapshot of a free agent at plan-time.
struct AgentRef {
    int agent_id = -1;
    int current_cell = -1;
    bool is_free = false;
    int idle_ticks = 0;             // consecutive ticks since last task completion
    int assigned_count = 0;         // total tasks currently assigned (for workload balance)
};

}  // namespace lorr
