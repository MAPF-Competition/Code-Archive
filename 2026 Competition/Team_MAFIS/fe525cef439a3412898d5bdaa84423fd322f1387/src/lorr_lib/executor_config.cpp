#include "lorr_lib/ExecutorConfig.h"

#include <fstream>
#include <iostream>

#include "nlohmann/json.hpp"

namespace lorr {

static void merge_from_json(ExecutorParams& p, const nlohmann::json& j) {
    if (j.contains("tau")) p.tau = j["tau"].get<float>();
    if (j.contains("lookahead")) p.lookahead = j["lookahead"].get<int>();
    if (j.contains("drift_threshold_multiplier")) p.drift_threshold_multiplier = j["drift_threshold_multiplier"].get<float>();
    if (j.contains("bottleneck_weight")) p.bottleneck_weight = j["bottleneck_weight"].get<float>();
    if (j.contains("bottleneck_window")) p.bottleneck_window = j["bottleneck_window"].get<int>();
    if (j.contains("neighbor_delay_factor")) p.neighbor_delay_factor = j["neighbor_delay_factor"].get<float>();
    if (j.contains("override_threshold")) p.override_threshold = j["override_threshold"].get<float>();
    if (j.contains("v4_enabled")) p.v4_enabled = j["v4_enabled"].get<bool>();
}

ExecutorConfig ExecutorConfig::load(const std::string& path) {
    ExecutorConfig cfg;
    std::ifstream f(path);
    if (!f) {
        std::cerr << "[executor_config] could not open " << path << " - using defaults\n";
        return cfg;
    }
    nlohmann::json j;
    try { f >> j; }
    catch (const std::exception& e) {
        std::cerr << "[executor_config] parse error: " << e.what() << "\n";
        return cfg;
    }
    if (j.contains("default")) merge_from_json(cfg.default_, j["default"]);
    for (auto& [k, v] : j.items()) {
        if (k == "default") continue;
        ExecutorParams p = cfg.default_;
        merge_from_json(p, v);
        cfg.per_map_[k] = p;
    }
    return cfg;
}

ExecutorParams ExecutorConfig::for_map(const std::string& map_filename) const {
    for (const auto& [k, v] : per_map_) {
        if (map_filename.find(k) != std::string::npos) return v;
    }
    return default_;
}

}  // namespace lorr
