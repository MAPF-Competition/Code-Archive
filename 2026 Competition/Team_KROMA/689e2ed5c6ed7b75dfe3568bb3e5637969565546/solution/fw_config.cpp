#include "fw_config.h"
#include "nlohmann/json.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace DefaultPlanner {
namespace {

fs::path executable_dir() {
    std::error_code ec;
    fs::path exe = fs::read_symlink("/proc/self/exe", ec);
    if (ec || exe.empty()) return {};
    return exe.parent_path();
}

void add_config_candidates(std::vector<fs::path>& candidates, const fs::path& root) {
    if (root.empty()) return;
    candidates.push_back(root / "solution" / "fw_ratios.json");
    candidates.push_back(root / "fw_ratios.json");
}

} // namespace

FWConfig& FWConfig::instance() {
    static FWConfig inst;
    return inst;
}

void FWConfig::try_load() {
    if (ready_) return;

    // Candidate paths tried in order; first existing file wins
    std::vector<fs::path> candidates;
    const char* env_path = std::getenv("LORR_FW_CONFIG");
    if (env_path && env_path[0] != '\0') {
        candidates.push_back(fs::path(env_path));
    }
    const char* storage_dir = std::getenv("LORR_LARGE_FILE_STORAGE_PATH");
    if (storage_dir && storage_dir[0] != '\0') {
        add_config_candidates(candidates, fs::path(storage_dir));
    }
    candidates.push_back(fs::path("solution") / "fw_ratios.json");
    candidates.push_back(fs::path(".") / "solution" / "fw_ratios.json");
    candidates.push_back(fs::path("..") / "solution" / "fw_ratios.json");

    const fs::path exe_dir = executable_dir();
    if (!exe_dir.empty()) {
        add_config_candidates(candidates, exe_dir);
        add_config_candidates(candidates, exe_dir.parent_path());
    }

    fs::path chosen;
    for (const auto& path : candidates) {
        std::error_code ec;
        if (fs::is_regular_file(path, ec) && !ec) {
            chosen = path;
            break;
        }
    }

    if (chosen.empty()) {
        std::cerr << "[FW-CFG] no config file found — using in-code default=" << default_ << "\n";
        return;
    }

    std::ifstream f(chosen);
    if (!f.is_open()) {
        std::cerr << "[FW-CFG] cannot open " << chosen << " — using default=" << default_ << "\n";
        return;
    }

    try {
        nlohmann::json j;
        f >> j;

        if (j.contains("default") && j["default"].is_number()) {
            default_ = j["default"].get<double>();
        }

        if (j.contains("ratios") && j["ratios"].is_object()) {
            for (auto it = j["ratios"].begin(); it != j["ratios"].end(); ++it) {
                if (it.value().is_number()) {
                    ratios_[it.key()] = it.value().get<double>();
                }
            }
        }

        ready_ = true;
        std::cerr << "[FW-CFG] loaded " << chosen
                  << " default=" << default_
                  << " entries=" << ratios_.size() << "\n";
    } catch (const std::exception& ex) {
        std::cerr << "[FW-CFG] parse failed: " << ex.what() << "\n";
        // leave ready_ = false; lookups will return in-code default
    }
}

double FWConfig::ratio_for(const std::string& map_name) const {
    // Strip trailing .map suffix if present
    std::string key = map_name;
    const std::string suffix = ".map";
    if (key.size() >= suffix.size() &&
        key.compare(key.size() - suffix.size(), suffix.size(), suffix) == 0) {
        key.erase(key.size() - suffix.size());
    }

    auto it = ratios_.find(key);
    if (it != ratios_.end()) {
        return it->second;
    }

    // Log once per unknown key using a local static set
    static std::unordered_map<std::string, bool> warned;
    if (warned.find(key) == warned.end()) {
        warned[key] = true;
        std::cerr << "[FW-CFG] no entry for map_name=" << key
                  << " — using default=" << default_ << "\n";
    }
    return default_;
}

}  // namespace DefaultPlanner
