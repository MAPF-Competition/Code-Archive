#pragma once
#include <algorithm>
#include <vector>

#include "../core/types.h"

namespace rovnou {

struct RegionGraph {
    int32_t R = 0;
    std::vector<int32_t> cell2region;
    std::vector<int32_t> adj_offsets;
    std::vector<int32_t> adj;
    std::vector<int16_t> portal_width;
    std::vector<float> static_capacity;
    std::vector<float> realized_capacity;
    bool is_open_partition = false;

    int region_of(Cell cell) const {
        if (cell < 0 || cell >= static_cast<Cell>(cell2region.size())) return -1;
        return cell2region[static_cast<size_t>(cell)];
    }

    std::vector<float> capacity_quota() const {
        std::vector<float> quota = realized_capacity.empty()
                                       ? static_capacity
                                       : realized_capacity;
        const size_t n = std::max(static_capacity.size(), quota.size());
        quota.resize(n, 0.0F);
        for (float& value : quota) value = std::max(0.0F, value);
        return quota;
    }
};

}  // namespace rovnou
