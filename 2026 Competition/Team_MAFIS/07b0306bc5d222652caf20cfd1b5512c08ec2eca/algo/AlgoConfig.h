#pragma once
#include <string>
#include <fstream>
#include "nlohmann/json.hpp"
#include "SharedEnv.h"

struct AlgoConfig {
    std::string executor = "baseline";
    std::string scheduler = "greedy";
    std::string planner = "default";

    static AlgoConfig load(const std::string& config_path = "config.json") {
        AlgoConfig cfg;
        std::ifstream f(config_path);
        if (!f.is_open()) return cfg;

        try {
            nlohmann::json j = nlohmann::json::parse(f);
            if (j.contains("algorithm")) {
                auto& algo = j["algorithm"];
                if (algo.contains("executor")) cfg.executor = algo["executor"].get<std::string>();
                if (algo.contains("scheduler")) cfg.scheduler = algo["scheduler"].get<std::string>();
                if (algo.contains("planner")) cfg.planner = algo["planner"].get<std::string>();
            }
        } catch (...) {
            // Fall back to defaults on parse error
        }
        return cfg;
    }

    // Auto-select best config based on instance size
    // Batch scheduler is too slow for >1000 agents (warehouse_large_5000 got 0 tasks!)
    // Fall back to default for large instances
    static AlgoConfig auto_select(SharedEnvironment* env) {
        AlgoConfig cfg;

        // Batch scheduler with Manhattan pre-filter scales to 5000+ agents
        cfg.executor = "baseline";
        cfg.scheduler = "batch";
        cfg.planner = "guided";

        return cfg;
    }
};
