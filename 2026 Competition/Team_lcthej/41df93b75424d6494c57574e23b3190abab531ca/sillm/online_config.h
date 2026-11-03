#pragma once

#include <optional>
#include <string>

#include "types.h"

class SharedEnvironment;

namespace sillm {

struct OnlineConfig {
    bool enabled = false;
    bool require_model = false;
    std::string model_path;
    std::string model_sha256;
    std::string model_manifest_path;
    std::string device = "cpu";
    std::string static_weights_path;
    GuidanceMode guidance_mode = GuidanceMode::BackwardDijkstra;
    ObservationMode observation_mode = ObservationMode::LorrV2;
    int observation_radius = 4;
    int horizon = 1;
    int timeout_guard_ms = 5;
    std::size_t guidance_cache_capacity = 64;
    std::size_t dynamic_expansion_budget = 100000;
    std::string config_error;
};

bool envFlagEnabled(const char* name, bool default_value = false);
std::optional<std::string> envString(const char* name);
OnlineConfig loadOnlineConfig(const SharedEnvironment& env);
std::string resolveAuxPath(const SharedEnvironment& env, const std::string& path);
bool verifyFileSha256(const std::string& path, const std::string& expected_hex, std::string* error = nullptr);
std::string sha256FileHex(const std::string& path, std::string* error = nullptr);
GuidanceMode parseGuidanceMode(const std::string& value, GuidanceMode fallback = GuidanceMode::BackwardDijkstra);
ObservationMode parseObservationMode(const std::string& value, ObservationMode fallback = ObservationMode::LorrV2);

} // namespace sillm
