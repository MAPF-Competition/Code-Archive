#pragma once

#include <memory>
#include <string>

#include "online_config.h"
#include "policy.h"

class SharedEnvironment;

namespace sillm {

struct ModelLoadResult {
    std::shared_ptr<NeuralPolicy> policy;
    bool backend_compiled = false;
    bool loaded_model = false;
    std::string message;
};

ModelLoadResult makeOnlinePolicy(const SharedEnvironment& env, const OnlineConfig& cfg);

} // namespace sillm
