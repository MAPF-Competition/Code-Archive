#include "observation.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace sillm {

std::size_t ObservationBatch::offset(int n, int c, int y, int x) const
{
    return (((static_cast<std::size_t>(n) * channels + c) * height + y) * width + x);
}

float ObservationBatch::at(int n, int c, int y, int x) const
{
    return data.at(offset(n, c, y, x));
}

void ObservationBatch::set(int n, int c, int y, int x, float value)
{
    data.at(offset(n, c, y, x)) = value;
}

bool ObservationBatch::validate(std::string* error) const
{
    if (batch < 0 || channels <= 0 || height <= 0 || width <= 0)
    {
        if (error) *error = "invalid observation shape metadata";
        return false;
    }
    const std::size_t expected = static_cast<std::size_t>(batch) * channels * height * width;
    if (data.size() != expected)
    {
        if (error) *error = "observation data size does not match shape";
        return false;
    }
    if (spec.channels() != channels || spec.diameter() != height || spec.diameter() != width)
    {
        if (error) *error = "observation spec does not match batch shape";
        return false;
    }
    return true;
}

ObservationSpec ObservationBuilder::paperV1Spec(int radius)
{
    ObservationSpec spec;
    spec.mode = ObservationMode::PaperV1;
    spec.radius = radius;
    spec.channel_names = {"obstacle", "dynamic_agent", "goal", "guidance"};
    return spec;
}

ObservationSpec ObservationBuilder::lorrV2Spec(int radius)
{
    ObservationSpec spec;
    spec.mode = ObservationMode::LorrV2;
    spec.radius = radius;
    spec.channel_names = {
        "obstacle", "dynamic_agent", "goal", "guidance",
        "orientation_east", "orientation_south", "orientation_west", "orientation_north",
        "counter_progress", "delayed", "delay_remaining", "reservation"};
    return spec;
}

ObservationBuilder::ObservationBuilder(ObservationSpec spec): spec_(std::move(spec))
{
    if (spec_.radius < 0) throw std::invalid_argument("ObservationBuilder radius must be non-negative");
    if (spec_.channel_names.empty()) throw std::invalid_argument("ObservationBuilder requires channels");
    if (spec_.mode == ObservationMode::PaperV1)
    {
        const std::vector<std::string> expected = {"obstacle", "dynamic_agent", "goal", "guidance"};
        if (spec_.channel_names != expected)
            throw std::invalid_argument("PaperV1 observation channel contract must remain obstacle,dynamic_agent,goal,guidance");
    }
}

ObservationBatch ObservationBuilder::build(const MapAdapter& map,
                                           const std::vector<AgentLocalState>& agents,
                                           const std::vector<GuidanceField>& guidance_fields) const
{
    if (guidance_fields.size() != agents.size())
        throw std::invalid_argument("ObservationBuilder requires one guidance field per agent");
    ObservationBatch batch;
    batch.spec = spec_;
    batch.batch = static_cast<int>(agents.size());
    batch.channels = spec_.channels();
    batch.height = spec_.diameter();
    batch.width = spec_.diameter();
    batch.data.assign(static_cast<std::size_t>(batch.batch) * batch.channels * batch.height * batch.width, 0.0f);

    for (int i = 0; i < static_cast<int>(agents.size()); ++i)
    {
        setCommonChannels(batch, i, map, agents, guidance_fields[i]);
        if (spec_.mode == ObservationMode::LorrV2)
            setLorrV2Channels(batch, i, map, agents[i], agents);
    }
    return batch;
}

void ObservationBuilder::setCommonChannels(ObservationBatch& batch,
                                           int agent_index,
                                           const MapAdapter& map,
                                           const std::vector<AgentLocalState>& agents,
                                           const GuidanceField& guidance) const
{
    std::unordered_set<int> occupied;
    for (const auto& a : agents)
        if (map.validIndex(a.location)) occupied.insert(a.location);

    const AgentLocalState& agent = agents.at(agent_index);
    const auto [center_r, center_c] = map.toRowCol(agent.location);
    double max_finite = 1.0;
    for (double d : guidance.distance)
        if (std::isfinite(d)) max_finite = std::max(max_finite, d);

    for (int dy = -spec_.radius; dy <= spec_.radius; ++dy)
    {
        for (int dx = -spec_.radius; dx <= spec_.radius; ++dx)
        {
            const int y = dy + spec_.radius;
            const int x = dx + spec_.radius;
            const int row = center_r + dy;
            const int col = center_c + dx;
            const int loc = map.toIndex(row, col);
            if (!map.passable(loc)) batch.set(agent_index, 0, y, x, 1.0f);
            if (occupied.count(loc) > 0) batch.set(agent_index, 1, y, x, 1.0f);
            if (loc == agent.target) batch.set(agent_index, 2, y, x, 1.0f);
            const double d = guidance.at(loc);
            const float g = std::isfinite(d) ? static_cast<float>(d / max_finite) : 1.0f;
            batch.set(agent_index, 3, y, x, g);
        }
    }
}

void ObservationBuilder::setLorrV2Channels(ObservationBatch& batch,
                                           int agent_index,
                                           const MapAdapter& map,
                                           const AgentLocalState& agent,
                                           const std::vector<AgentLocalState>& agents) const
{
    const int center = spec_.radius;
    const int ori = (agent.orientation % 4 + 4) % 4;
    batch.set(agent_index, 4 + ori, center, center, 1.0f);
    const float progress = agent.max_counter <= 0 ? 0.0f : static_cast<float>(agent.action_counter) / static_cast<float>(agent.max_counter);
    batch.set(agent_index, 8, center, center, std::max(0.0f, std::min(1.0f, progress)));
    batch.set(agent_index, 9, center, center, agent.delayed ? 1.0f : 0.0f);
    const float delay_norm = agent.max_counter <= 0 ? static_cast<float>(agent.delay_remaining)
                                                    : static_cast<float>(agent.delay_remaining) / static_cast<float>(agent.max_counter);
    batch.set(agent_index, 10, center, center, std::max(0.0f, delay_norm));

    const auto [center_r, center_c] = map.toRowCol(agent.location);
    for (const auto& a : agents)
    {
        if (!map.validIndex(a.reserved_location)) continue;
        const auto [rr, rc] = map.toRowCol(a.reserved_location);
        const int y = rr - center_r + spec_.radius;
        const int x = rc - center_c + spec_.radius;
        if (y >= 0 && y < batch.height && x >= 0 && x < batch.width)
            batch.set(agent_index, 11, y, x, 1.0f);
    }
}

} // namespace sillm
