#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "observation.h"
#include "types.h"

namespace sillm {

struct PolicyOutput {
    int batch = 0;
    std::vector<std::array<double, 5>> logits;
    bool available = false;
    std::string error;

    bool validate(std::string* validation_error = nullptr) const;
};

class NeuralPolicy {
public:
    virtual ~NeuralPolicy() = default;
    virtual bool isAvailable() const = 0;
    virtual PolicyOutput infer(const ObservationBatch& observations) = 0;
};

class UnavailablePolicy final : public NeuralPolicy {
public:
    explicit UnavailablePolicy(std::string reason = "policy backend is unavailable");
    bool isAvailable() const override { return false; }
    PolicyOutput infer(const ObservationBatch& observations) override;

private:
    std::string reason_;
};

class MockNeuralPolicy final : public NeuralPolicy {
public:
    MockNeuralPolicy() = default;
    explicit MockNeuralPolicy(std::vector<CardinalAction> preferred_actions);

    bool isAvailable() const override { return true; }
    PolicyOutput infer(const ObservationBatch& observations) override;
    void setPreferredActions(std::vector<CardinalAction> preferred_actions);

private:
    std::vector<CardinalAction> preferred_actions_;
};

PolicyOutput makeGuidanceFallbackLogits(const MapAdapter& map,
                                        const std::vector<AgentLocalState>& agents,
                                        const std::vector<GuidanceField>& guidance_fields);

std::vector<CardinalAction> rankedActionsForAgent(const MapAdapter& map,
                                                  const AgentLocalState& agent,
                                                  const std::array<double, 5>& logits,
                                                  const GuidanceField* guidance);

} // namespace sillm
