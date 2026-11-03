#include "lorr_lib/CandidatePruner.h"

namespace lorr {

CandidatePruner::CandidatePruner(int rows, int cols) : index_(rows, cols) {}

void CandidatePruner::add_task(int task_id, int first_errand_cell) {
    index_.insert(task_id, first_errand_cell);
}

void CandidatePruner::remove_task(int task_id) {
    index_.remove(task_id);
}

void CandidatePruner::clear() {
    index_.clear();
}

std::vector<int> CandidatePruner::top_k(int agent_cell, int k) const {
    return index_.k_nearest(agent_cell, k);
}

}  // namespace lorr
