#pragma once
#include <algorithm>
#include <vector>

#include "../static/region_graph.h"

namespace rovnou {

struct CapacitySample {
    std::vector<float> realized_completions;
};

struct CapacityEstimator {
    static RegionGraph apply(const RegionGraph& regions,
                             const CapacitySample& sample, float alpha) {
        RegionGraph next = regions;
        const float a = std::max(0.0F, std::min(1.0F, alpha));
        const size_t n = std::max(next.realized_capacity.size(),
                                  sample.realized_completions.size());
        next.realized_capacity.resize(n, 0.0F);
        for (size_t i = 0; i < n; ++i) {
            const float old_value = i < regions.realized_capacity.size()
                                        ? regions.realized_capacity[i]
                                        : 0.0F;
            const float sample_value = i < sample.realized_completions.size()
                                           ? sample.realized_completions[i]
                                           : old_value;
            next.realized_capacity[i] = old_value * (1.0F - a) +
                                        sample_value * a;
        }
        return next;
    }
};

}  // namespace rovnou
