#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "capacity_estimator.h"
#include "field_phi.h"

namespace rovnou {

struct SlowLoopState {
    RegionGraph regions;
    FieldPhi field;
    std::uint64_t generation = 0;
};

struct SlowLoopInput {
    CapacitySample sample;
    float alpha = 0.25F;
    std::uint32_t epoch = 0;
};

struct SlowLoopResult {
    SlowLoopState state;
    float capacity_error = 0.0F;
};

class SlowLoop {
  public:
    static SlowLoopResult update(const SlowLoopState& state,
                                 const SlowLoopInput& input) {
        const RegionGraph updated_regions =
            CapacityEstimator::apply(state.regions, input.sample, input.alpha);
        const std::uint64_t next_generation = state.generation + 1;

        SlowLoopState next;
        next.regions = updated_regions;
        next.generation = next_generation;
        next.field = FieldPhi::from_region_pressure(
            updated_regions, next_generation, input.epoch);

        return SlowLoopResult{
            next,
            mean_abs_capacity_error(updated_regions, input.sample),
        };
    }

  private:
    static float mean_abs_capacity_error(const RegionGraph& regions,
                                         const CapacitySample& sample) {
        const size_t n = std::min(regions.realized_capacity.size(),
                                  sample.realized_completions.size());
        if (n == 0) return 0.0F;
        float total = 0.0F;
        for (size_t i = 0; i < n; ++i) {
            total += std::fabs(regions.realized_capacity[i] -
                               sample.realized_completions[i]);
        }
        return total / static_cast<float>(n);
    }
};

}  // namespace rovnou
