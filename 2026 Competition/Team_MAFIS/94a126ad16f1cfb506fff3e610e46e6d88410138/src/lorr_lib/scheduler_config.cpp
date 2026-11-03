#include "lorr_lib/SchedulerConfig.h"

#include <fstream>
#include <iostream>

#include "nlohmann/json.hpp"

namespace lorr {

static void merge_from_json(SchedulerParams& p, const nlohmann::json& j) {
    if (j.contains("solver"))       p.solver = j["solver"].get<std::string>();
    if (j.contains("k_prune"))      p.k_prune = j["k_prune"].get<int>();
    if (j.contains("destroy_frac")) p.destroy_frac = j["destroy_frac"].get<float>();
    if (j.contains("max_lns_iters"))p.max_lns_iters = j["max_lns_iters"].get<int>();
    if (j.contains("w_len"))        p.w_len = j["w_len"].get<float>();
    if (j.contains("w_delay"))      p.w_delay = j["w_delay"].get<float>();
    if (j.contains("w_cong"))       p.w_cong = j["w_cong"].get<float>();
    if (j.contains("w_idle"))       p.w_idle = j["w_idle"].get<float>();
    if (j.contains("w_balance"))    p.w_balance = j["w_balance"].get<float>();
    if (j.contains("expected_delay_duration")) p.expected_delay_duration = j["expected_delay_duration"].get<float>();
}

SchedulerConfig SchedulerConfig::load(const std::string& path) {
    SchedulerConfig cfg;
    std::ifstream f(path);
    if (!f) {
        std::cerr << "[scheduler_config] could not open " << path << " - using defaults\n";
        return cfg;
    }
    nlohmann::json j;
    try {
        f >> j;
    } catch (const std::exception& e) {
        std::cerr << "[scheduler_config] parse error: " << e.what() << " - using defaults\n";
        return cfg;
    }
    if (j.contains("default")) merge_from_json(cfg.default_, j["default"]);
    for (auto& [k, v] : j.items()) {
        if (k == "default") continue;
        SchedulerParams p = cfg.default_;   // inherit default
        merge_from_json(p, v);
        cfg.per_map_[k] = p;
    }
    return cfg;
}

SchedulerParams SchedulerConfig::for_map(const std::string& map_filename) const {
    for (const auto& [k, v] : per_map_) {
        if (map_filename.find(k) != std::string::npos) return v;
    }
    return default_;
}

}  // namespace lorr
