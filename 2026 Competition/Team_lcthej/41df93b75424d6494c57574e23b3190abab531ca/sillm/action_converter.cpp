#include "action_converter.h"

#include <algorithm>

namespace sillm {

Action ActionConverter::convertOne(const MapAdapter& map, const AgentLocalState& agent, CardinalAction selected_action)
{
    const int id = agent.agent_id >= 0 ? agent.agent_id : agent.location;
    PendingMove& pending = pending_[id];

    if (pending.active)
    {
        if (agent.location == pending.target)
        {
            pending = PendingMove{};
        }
        else if (agent.location == pending.source)
        {
            return actionForPending(agent, pending);
        }
        else
        {
            pending = PendingMove{};
            return Action::W;
        }
    }

    if (selected_action == CardinalAction::Wait) return Action::W;
    const int target = map.neighbor(agent.location, selected_action);
    if (target < 0) return Action::W;

    pending.active = true;
    pending.direction = selected_action;
    pending.source = agent.location;
    pending.target = target;
    return actionForPending(agent, pending);
}

std::vector<Action> ActionConverter::convertBatch(const MapAdapter& map,
                                                  const std::vector<AgentLocalState>& agents,
                                                  const std::vector<CardinalAction>& selected_actions)
{
    std::vector<Action> out;
    out.reserve(agents.size());
    for (int i = 0; i < static_cast<int>(agents.size()); ++i)
    {
        const CardinalAction action = i < static_cast<int>(selected_actions.size()) ? selected_actions[i] : CardinalAction::Wait;
        out.push_back(convertOne(map, agents[i], action));
    }
    return out;
}

const PendingMove& ActionConverter::pendingFor(int agent_id) const
{
    auto it = pending_.find(agent_id);
    if (it == pending_.end()) return empty_pending_;
    return it->second;
}

void ActionConverter::resetAgent(int agent_id)
{
    pending_.erase(agent_id);
}

void ActionConverter::resetAll()
{
    pending_.clear();
}

Action ActionConverter::actionForPending(const AgentLocalState& agent, PendingMove& pending)
{
    const int desired = cardinalToOrientation(pending.direction);
    if (desired < 0) return Action::W;
    const int current = (agent.orientation % 4 + 4) % 4;
    if (current == desired) return Action::FW;
    return rotationToward(current, pending.direction);
}

Action ActionConverter::rotationToward(int current_orientation, CardinalAction desired) const
{
    const int desired_orientation = cardinalToOrientation(desired);
    if (desired_orientation < 0) return Action::W;
    const int current = (current_orientation % 4 + 4) % 4;
    const int clockwise = (desired_orientation - current + 4) % 4;
    const int counter = (current - desired_orientation + 4) % 4;
    if (clockwise == 0) return Action::FW;
    if (clockwise < counter) return Action::CR;
    if (counter < clockwise) return Action::CCR;
    return Action::CR; // 180-degree tie: deterministic clockwise first, no fake FW.
}

} // namespace sillm
