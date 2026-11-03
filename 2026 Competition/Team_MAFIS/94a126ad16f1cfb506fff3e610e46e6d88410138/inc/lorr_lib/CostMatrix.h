#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "lorr_lib/PrecomputedData.h"
#include "lorr_lib/TaskRef.h"   // provides both TaskRef and AgentRef

namespace lorr {

class CostMatrix {
public:
    struct Config {
        float w_len = 1.0f;
        float w_delay = 0.5f;
        float w_cong = 1.0f;
        float w_idle = 0.1f;
        float w_balance = 0.5f;
        float p_delay_eff = 0.0f;
        float expected_delay_duration = 0.0f;
    };

    CostMatrix(const PrecomputedData& pd, const Config& cfg);
    float cost(const AgentRef& a, const TaskRef& t);
    void clear_cache();

private:
    const PrecomputedData& pd_;
    Config cfg_;
    std::unordered_map<std::uint64_t, float> cache_;

    // O(1) reverse lookup: cell_id -> index into pd_.key_cells.
    // Without this, large maps like orz900d (978k cells, 1k+ key_cells) were
    // hitting O(n) scans per distance query, timing out on the 1s plan budget.
    std::unordered_map<int, int> key_cell_to_idx_;

    float distance(int from_cell, int to_cell) const;
    float multi_errand_len(const AgentRef& a, const TaskRef& t) const;
    float delay_cost(int path_len) const;
    float congestion_cost(int from_cell, int to_cell) const;
    int   cell_to_h_key_index(int cell) const;
};

}  // namespace lorr
