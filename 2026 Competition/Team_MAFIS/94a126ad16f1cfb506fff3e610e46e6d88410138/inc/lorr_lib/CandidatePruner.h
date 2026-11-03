#pragma once

#include <vector>

#include "lorr_lib/SpatialIndex.h"

namespace lorr {

// Wraps SpatialIndex with task-specific semantics. Tasks have ids (from LORR
// task_pool) and first-errand cells. Agents query "top-k nearest free task"
// by first-errand cell. Multi-errand cost refinement happens downstream in
// CostMatrix (Plan 2).
class CandidatePruner {
public:
    CandidatePruner(int rows, int cols);

    void add_task(int task_id, int first_errand_cell);
    void remove_task(int task_id);
    void clear();
    int  size() const { return index_.size(); }

    // Return up to k nearest task ids by grid Chebyshev distance.
    std::vector<int> top_k(int agent_cell, int k) const;

private:
    SpatialIndex index_;
};

}  // namespace lorr
