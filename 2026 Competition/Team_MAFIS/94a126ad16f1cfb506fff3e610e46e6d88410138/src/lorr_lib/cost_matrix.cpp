#include "lorr_lib/CostMatrix.h"
#include <cstddef>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace lorr {

CostMatrix::CostMatrix(const PrecomputedData& pd, const Config& cfg)
    : pd_(pd), cfg_(cfg) {
    // Build O(1) reverse index once. Without this, large maps (orz900d ~1k
    // key_cells, iron_harvest ~2k key_cells) timed out via per-call O(n) scan.
    key_cell_to_idx_.reserve(pd_.key_cells.size() * 2);
    for (size_t i = 0; i < pd_.key_cells.size(); ++i) {
        key_cell_to_idx_[pd_.key_cells[i]] = (int)i;
    }
}

void CostMatrix::clear_cache() { cache_.clear(); }

int CostMatrix::cell_to_h_key_index(int cell) const {
    auto it = key_cell_to_idx_.find(cell);
    return it == key_cell_to_idx_.end() ? -1 : it->second;
}

float CostMatrix::distance(int from_cell, int to_cell) const {
    int idx_from = cell_to_h_key_index(from_cell);
    int idx_to   = cell_to_h_key_index(to_cell);
    int idx = (idx_from >= 0) ? idx_from : idx_to;
    if (idx < 0) {
        int fr = from_cell / pd_.cols, fc = from_cell % pd_.cols;
        int tr = to_cell / pd_.cols, tc = to_cell % pd_.cols;
        return (float)(std::abs(fr - tr) + std::abs(fc - tc));  // Manhattan fallback
    }
    int target = (idx == idx_from) ? to_cell : from_cell;
    int d = pd_.h_table[idx][target];
    if (d == INT32_MAX) return 1e9f;  // unreachable
    return (float)d;
}

float CostMatrix::multi_errand_len(const AgentRef& a, const TaskRef& t) const {
    if (t.errand_cells.empty()) return 0.0f;
    float total = distance(a.current_cell, t.errand_cells[0]);
    for (size_t i = 1; i < t.errand_cells.size(); ++i) {
        total += distance(t.errand_cells[i - 1], t.errand_cells[i]);
    }
    return total;
}

float CostMatrix::delay_cost(int path_len) const {
    if (cfg_.p_delay_eff <= 0.0f) return 0.0f;
    return cfg_.p_delay_eff * cfg_.expected_delay_duration * (float)path_len;
}

float CostMatrix::congestion_cost(int from_cell, int to_cell) const {
    if (cfg_.w_cong <= 0.0f || pd_.traffic_prefix_sum.empty()) return 0.0f;
    int fr = from_cell / pd_.cols, fc = from_cell % pd_.cols;
    int tr = to_cell / pd_.cols, tc = to_cell % pd_.cols;
    int r1 = std::min(fr, tr), r2 = std::max(fr, tr);
    int c1 = std::min(fc, tc), c2 = std::max(fc, tc);
    int cols_p1 = pd_.cols + 1;
    float sum = pd_.traffic_prefix_sum[(r2 + 1) * cols_p1 + (c2 + 1)]
              - pd_.traffic_prefix_sum[(r2 + 1) * cols_p1 + c1]
              - pd_.traffic_prefix_sum[r1 * cols_p1 + (c2 + 1)]
              + pd_.traffic_prefix_sum[r1 * cols_p1 + c1];
    return sum;
}

float CostMatrix::cost(const AgentRef& a, const TaskRef& t) {
    std::uint64_t key = (std::uint64_t)(unsigned)a.agent_id << 32
                      | (std::uint64_t)(unsigned)t.task_id;
    auto it = cache_.find(key);
    if (it != cache_.end()) return it->second;

    float path_len = multi_errand_len(a, t);
    float cost = cfg_.w_len * path_len
               + cfg_.w_delay * delay_cost((int)path_len)
               - cfg_.w_idle * (float)a.idle_ticks
               + cfg_.w_balance * (float)a.assigned_count;

    if (!t.errand_cells.empty()) {
        cost += cfg_.w_cong * congestion_cost(a.current_cell, t.errand_cells[0]);
    }

    cache_[key] = cost;
    return cost;
}

}  // namespace lorr
