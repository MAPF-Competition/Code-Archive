#pragma once

#include <string>
#include <unordered_map>

namespace lorr {

struct ExecutorParams {
    float tau = 0.55f;
    int   lookahead = 4;
    float drift_threshold_multiplier = 1.0f;
    float bottleneck_weight = 0.6f;
    int   bottleneck_window = 3;
    float neighbor_delay_factor = 0.9f;
    // v3 delay-driven STOP gating: override fires when observed delay rate
    // (moving avg over 500 ticks) exceeds this threshold. Default 0.005 fires
    // on warehouse/large maps with real delay load. Set to 1.0 to disable
    // entirely on tight small maps where over-STOP causes chain wait.
    float override_threshold = 0.005f;
    // v4 swap-pair + same-target conflict resolution. Default false — server
    // run 2026-04-19 showed v4 ON cost fulfill-B -0.121 and fulfill-C -0.341
    // (warehouse agents stack tightly in aisles; v4 STOPs cause chain stall).
    // Keep code available for future per-map enable on tight maps where
    // swap conflicts dominate.
    bool v4_enabled = false;
};

class ExecutorConfig {
public:
    static ExecutorConfig load(const std::string& path);
    ExecutorParams for_map(const std::string& map_filename) const;

private:
    std::unordered_map<std::string, ExecutorParams> per_map_;
    ExecutorParams default_;
};

}  // namespace lorr
