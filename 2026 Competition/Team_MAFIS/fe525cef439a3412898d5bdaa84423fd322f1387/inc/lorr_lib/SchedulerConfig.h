#pragma once

#include <string>
#include <unordered_map>

namespace lorr {

struct SchedulerParams {
    std::string solver = "greedy_lns";
    int k_prune = 30;
    float destroy_frac = 0.07f;
    int max_lns_iters = 200;
    float w_len = 1.0f;
    float w_delay = 0.5f;
    float w_cong = 1.0f;
    float w_idle = 0.1f;
    float w_balance = 0.5f;
    float expected_delay_duration = 20.0f;  // approx for blended pDelay
};

class SchedulerConfig {
public:
    // Load a JSON config; returns a set of per-map params with a "default" fallback.
    // On parse failure or missing file, returns config with only "default" using
    // SchedulerParams defaults.
    static SchedulerConfig load(const std::string& path);

    // Lookup params for a given map filename. Matches by substring in key name.
    // E.g. "maps/iron_harvest/scene.map" matches entry "iron_harvest".
    SchedulerParams for_map(const std::string& map_filename) const;

private:
    std::unordered_map<std::string, SchedulerParams> per_map_;
    SchedulerParams default_;
};

}  // namespace lorr
