#include "runtime.h"

#include <stdexcept>

namespace sillm {

SillmRuntime::SillmRuntime(std::shared_ptr<GuidanceProvider> guidance_provider,
                           std::shared_ptr<NeuralPolicy> policy,
                           RuntimeOptions options):
    guidance_provider_(std::move(guidance_provider)), policy_(std::move(policy)), options_(options)
{
    if (options_.observation_radius < 0) options_.observation_radius = 0;
}

RuntimeOutput SillmRuntime::plan(const RuntimeInput& input)
{
    if (nearTimeout(input)) return waitFallback(input, "near-timeout guard triggered", true);
    if (input.agents.empty()) return RuntimeOutput{};

    RuntimeStatus status;
    std::vector<GuidanceField> guidance = buildGuidance(input, status);
    if (nearTimeout(input))
    {
        RuntimeOutput out = waitFallback(input, "near-timeout after guidance", true);
        out.status.used_guidance_fallback = status.used_guidance_fallback;
        return out;
    }
    for (const auto& field : guidance)
    {
        if (!field.available)
        {
            RuntimeOutput out = waitFallback(input, "guidance unavailable after fallback; issuing safe waits", false);
            out.status.used_guidance_fallback = true;
            out.status.reason += status.reason.empty() ? "" : "; " + status.reason;
            return out;
        }
    }

    const ObservationSpec spec = options_.observation_mode == ObservationMode::PaperV1
                                     ? ObservationBuilder::paperV1Spec(options_.observation_radius)
                                     : ObservationBuilder::lorrV2Spec(options_.observation_radius);
    ObservationBuilder builder(spec);
    ObservationBatch observations = builder.build(input.map, input.agents, guidance);

    PolicyOutput policy_output;
    if (!policy_ || !policy_->isAvailable())
    {
        status.used_policy_fallback = true;
        if (!status.reason.empty()) status.reason += "; ";
        status.reason += "policy unavailable; using guidance fallback logits";
        policy_output = makeGuidanceFallbackLogits(input.map, input.agents, guidance);
    }
    else
    {
        policy_output = policy_->infer(observations);
        std::string validation_error;
        if (!policy_output.validate(&validation_error))
        {
            status.used_policy_fallback = true;
            if (!status.reason.empty()) status.reason += "; ";
            status.reason += "policy output invalid: " + validation_error + "; using guidance fallback logits";
            policy_output = makeGuidanceFallbackLogits(input.map, input.agents, guidance);
        }
    }

    if (nearTimeout(input))
    {
        RuntimeOutput out = waitFallback(input, "near-timeout after policy", true);
        out.status.used_guidance_fallback = status.used_guidance_fallback;
        out.status.used_policy_fallback = status.used_policy_fallback;
        out.status.reason += status.reason.empty() ? "" : "; " + status.reason;
        return out;
    }

    LearnablePIBT pibt({options_.pibt_max_depth, true});
    LearnablePIBTResult pibt_result = pibt.plan(input.map, input.agents, policy_output, guidance, input.priorities);

    RuntimeOutput out;
    out.high_level_actions = pibt_result.actions;
    out.next_locations = pibt_result.next_locations;
    out.lorr_actions = converter_.convertBatch(input.map, input.agents, out.high_level_actions);
    out.status = status;
    if (pibt_result.used_wait_fallback)
    {
        if (!out.status.reason.empty()) out.status.reason += "; ";
        out.status.reason += "CS-PIBT used wait fallback";
    }
    if (pibt_result.bounded_recursion_triggered)
    {
        if (!out.status.reason.empty()) out.status.reason += "; ";
        out.status.reason += "CS-PIBT bounded recursion triggered";
    }
    return out;
}

bool SillmRuntime::nearTimeout(const RuntimeInput& input) const
{
    if (input.deadline == std::chrono::steady_clock::time_point::max()) return false;
    return std::chrono::steady_clock::now() + options_.timeout_guard >= input.deadline;
}

RuntimeOutput SillmRuntime::waitFallback(const RuntimeInput& input, const std::string& reason, bool timeout) const
{
    RuntimeOutput out;
    out.lorr_actions.assign(input.agents.size(), Action::W);
    out.high_level_actions.assign(input.agents.size(), CardinalAction::Wait);
    out.next_locations.reserve(input.agents.size());
    for (const auto& a : input.agents) out.next_locations.push_back(a.location);
    out.status.used_timeout_fallback = timeout;
    out.status.reason = reason;
    return out;
}

std::vector<GuidanceField> SillmRuntime::buildGuidance(const RuntimeInput& input, RuntimeStatus& status)
{
    std::vector<GuidanceField> fields;
    fields.reserve(input.agents.size());

    std::shared_ptr<GuidanceProvider> provider = guidance_provider_;
    BackwardDijkstraGuidance bd(input.map, options_.guidance_cache_capacity);
    if (!provider)
    {
        provider = std::shared_ptr<GuidanceProvider>(&bd, [](GuidanceProvider*){});
        status.used_guidance_fallback = true;
        status.reason = "guidance provider unavailable; using per-call BD fallback";
    }

    for (const auto& agent : input.agents)
    {
        GuidanceField field = provider->getGuidance(agent.target,
                                                    input.traffic.empty() ? nullptr : &input.traffic,
                                                    options_.dynamic_expansion_budget);
        if (!field.available)
        {
            status.used_guidance_fallback = true;
            GuidanceField bd_field = bd.getGuidance(agent.target);
            if (bd_field.available)
            {
                bd_field.requested_mode = field.requested_mode;
                bd_field.fallback = true;
                bd_field.fallback_reason = field.fallback_reason.empty() ? "primary guidance unavailable" : field.fallback_reason;
                field = bd_field;
            }
            else
            {
                field = GuidanceField{};
                field.requested_mode = GuidanceMode::Fallback;
                field.effective_mode = GuidanceMode::Unavailable;
                field.target = agent.target;
                field.distance.assign(input.map.size(), kInfDistance);
                field.available = false;
                field.fallback = true;
                field.fallback_reason = "no guidance available; runtime will rely on waits/guidance logits with infinities";
            }
        }
        if (field.fallback)
        {
            status.used_guidance_fallback = true;
            if (!status.reason.empty()) status.reason += "; ";
            status.reason += "guidance fallback for target " + std::to_string(agent.target) + ": " + field.fallback_reason;
        }
        fields.push_back(std::move(field));
    }
    return fields;
}

} // namespace sillm
