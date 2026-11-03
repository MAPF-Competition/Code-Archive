#pragma once

#include <chrono>
#include <memory>
#include <vector>

#include "action_converter.h"
#include "guidance.h"
#include "learnable_pibt.h"
#include "observation.h"
#include "policy.h"

namespace sillm {

struct RuntimeInput {
    MapAdapter map;
    std::vector<AgentLocalState> agents;
    std::vector<double> traffic;
    std::vector<double> priorities;
    std::chrono::steady_clock::time_point deadline = std::chrono::steady_clock::time_point::max();
};

struct RuntimeOutput {
    std::vector<Action> lorr_actions;
    std::vector<CardinalAction> high_level_actions;
    std::vector<int> next_locations;
    RuntimeStatus status;
};

class SillmRuntime {
public:
    SillmRuntime(std::shared_ptr<GuidanceProvider> guidance_provider,
                 std::shared_ptr<NeuralPolicy> policy,
                 RuntimeOptions options = {});

    RuntimeOutput plan(const RuntimeInput& input);
    ActionConverter& actionConverter() { return converter_; }
    const ActionConverter& actionConverter() const { return converter_; }

private:
    bool nearTimeout(const RuntimeInput& input) const;
    RuntimeOutput waitFallback(const RuntimeInput& input, const std::string& reason, bool timeout) const;
    std::vector<GuidanceField> buildGuidance(const RuntimeInput& input, RuntimeStatus& status);

    std::shared_ptr<GuidanceProvider> guidance_provider_;
    std::shared_ptr<NeuralPolicy> policy_;
    RuntimeOptions options_;
    ActionConverter converter_;
};

} // namespace sillm
