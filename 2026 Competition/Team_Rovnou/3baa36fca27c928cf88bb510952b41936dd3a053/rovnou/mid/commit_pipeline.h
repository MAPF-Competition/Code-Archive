#pragma once
#include <algorithm>
#include <cstdint>

#include "../telemetry/kpi.h"

namespace rovnou {

struct CommitPipeline {
    int cadence_ticks = 1;
    int staged_depth_max = 1;
    CommitPipelineMetrics metrics;

    CommitPipeline with_observation(float staged_depth,
                                    float admission_per_tick,
                                    bool queue_empty) const {
        CommitPipeline next = *this;
        next.metrics.commit_cadence_ticks =
            static_cast<float>(std::max(1, cadence_ticks));
        next.metrics.staged_depth_mean =
            (next.metrics.staged_depth_mean + staged_depth) * 0.5F;
        next.metrics.staged_depth_p50 = staged_depth;
        next.metrics.admission_per_tick = admission_per_tick;
        next.metrics.empty_queue_ticks += queue_empty ? 1u : 0u;
        return next;
    }
};

}  // namespace rovnou
