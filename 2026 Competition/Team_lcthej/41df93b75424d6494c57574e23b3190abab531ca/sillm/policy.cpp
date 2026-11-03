#include "policy.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sillm {

bool PolicyOutput::validate(std::string* validation_error) const
{
    if (!available)
    {
        if (validation_error) *validation_error = error.empty() ? "policy output unavailable" : error;
        return false;
    }
    if (batch < 0 || static_cast<int>(logits.size()) != batch)
    {
        if (validation_error) *validation_error = "policy output batch/logits size mismatch";
        return false;
    }
    for (const auto& row : logits)
    {
        for (double v : row)
        {
            if (!std::isfinite(v))
            {
                if (validation_error) *validation_error = "policy output contains non-finite logits";
                return false;
            }
        }
    }
    return true;
}

UnavailablePolicy::UnavailablePolicy(std::string reason): reason_(std::move(reason)) {}

PolicyOutput UnavailablePolicy::infer(const ObservationBatch& observations)
{
    PolicyOutput out;
    out.batch = observations.batch;
    out.available = false;
    out.error = reason_;
    return out;
}

MockNeuralPolicy::MockNeuralPolicy(std::vector<CardinalAction> preferred_actions):
    preferred_actions_(std::move(preferred_actions))
{
}

void MockNeuralPolicy::setPreferredActions(std::vector<CardinalAction> preferred_actions)
{
    preferred_actions_ = std::move(preferred_actions);
}

PolicyOutput MockNeuralPolicy::infer(const ObservationBatch& observations)
{
    PolicyOutput out;
    out.batch = observations.batch;
    out.available = true;
    out.logits.resize(observations.batch);
    for (int i = 0; i < observations.batch; ++i)
    {
        out.logits[i] = {0.0, 0.0, 0.0, 0.0, -0.5};
        CardinalAction preferred = CardinalAction::Wait;
        if (!preferred_actions_.empty())
            preferred = preferred_actions_[std::min<std::size_t>(i, preferred_actions_.size() - 1)];
        out.logits[i][static_cast<int>(preferred)] = 10.0;
    }
    return out;
}

PolicyOutput makeGuidanceFallbackLogits(const MapAdapter& map,
                                        const std::vector<AgentLocalState>& agents,
                                        const std::vector<GuidanceField>& guidance_fields)
{
    PolicyOutput out;
    out.batch = static_cast<int>(agents.size());
    out.available = true;
    out.logits.resize(agents.size());
    for (int i = 0; i < static_cast<int>(agents.size()); ++i)
    {
        out.logits[i] = {-1000.0, -1000.0, -1000.0, -1000.0, -1000.0};
        const GuidanceField* field = i < static_cast<int>(guidance_fields.size()) ? &guidance_fields[i] : nullptr;
        for (CardinalAction action : {CardinalAction::East, CardinalAction::South, CardinalAction::West, CardinalAction::North, CardinalAction::Wait})
        {
            int loc = action == CardinalAction::Wait ? agents[i].location : map.neighbor(agents[i].location, action);
            if (loc < 0) continue;
            const double d = field ? field->at(loc) : kInfDistance;
            out.logits[i][static_cast<int>(action)] = std::isfinite(d) ? -d : -1e6;
        }
    }
    return out;
}

std::vector<CardinalAction> rankedActionsForAgent(const MapAdapter& map,
                                                  const AgentLocalState& agent,
                                                  const std::array<double, 5>& logits,
                                                  const GuidanceField* guidance)
{
    std::vector<CardinalAction> actions = {
        CardinalAction::East, CardinalAction::South, CardinalAction::West, CardinalAction::North, CardinalAction::Wait};
    std::stable_sort(actions.begin(), actions.end(), [&](CardinalAction a, CardinalAction b) {
        const double la = logits[static_cast<int>(a)];
        const double lb = logits[static_cast<int>(b)];
        if (std::abs(la - lb) > 1e-9) return la > lb;
        const int loca = a == CardinalAction::Wait ? agent.location : map.neighbor(agent.location, a);
        const int locb = b == CardinalAction::Wait ? agent.location : map.neighbor(agent.location, b);
        const double da = guidance ? guidance->at(loca) : kInfDistance;
        const double db = guidance ? guidance->at(locb) : kInfDistance;
        if (std::isfinite(da) != std::isfinite(db)) return std::isfinite(da);
        if (std::abs(da - db) > 1e-9) return da < db;
        return static_cast<int>(a) < static_cast<int>(b);
    });
    return actions;
}

} // namespace sillm
