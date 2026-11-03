#include "Pibt.hpp"

#include <algorithm>

#include <ash/common/AshError.hpp>
#include <ash/common/PlanConversions.hpp>

using namespace ash::traffic_planner;

class Pibt::InCurrentChainGuard
{
public:
    InCurrentChainGuard(Pibt& parent, const Agent& agent) : _parent(parent), _agent(agent)
    {
        _parent._inCurrentChain[_agent.id] = true;
    }

    ~InCurrentChainGuard() { _parent._inCurrentChain[_agent.id] = false; }

private:
    Pibt& _parent;
    const Agent& _agent;
};

Pibt::Pibt(const Map& map,
           const ActionModel& actionModel,
           const INeighborGenerator& neighborGenerator,
           const IHeuristic& heuristic,
           const IActionRecommender& actionRecommender)
    : _map(map)
    , _actionModel(actionModel)
    , _successorGenerator(neighborGenerator)
    , _heuristic(heuristic)
    , _actionRecommender(actionRecommender)
    , _loopPreferredActionPath(false)
{}

void Pibt::schedule(const std::vector<Agent*>& agents)
{
    setup(agents);
    for (const auto* agent : agents)
    {
        if (_scheduledActions[agent->id].highLevelAction
            && !_scheduledActions[agent->id].lowLevelAction)
        {
            pibt(*agent);
        }
    }
    for (const auto* agent : agents)
    {
        if (!_scheduledActions[agent->id].lowLevelAction)
        {
            pibt(*agent);
        }
    }
}

void Pibt::reset()
{
    for (auto& scheduledAction : _scheduledActions)
    {
        scheduledAction.highLevelAction.reset();
        scheduledAction.lowLevelAction.reset();
    }
}

ash::Action Pibt::getScheduledAction(AgentId agentId) const
{
    return _scheduledActions[agentId].lowLevelAction.value_or(Action::WAIT);
}

bool Pibt::PrioritizedAction::operator<(const PrioritizedAction& other) const
{
    if (fCost != other.fCost)
    {
        return fCost < other.fCost;
    }

    return action < other.action;
}

void Pibt::setup(const std::vector<Agent*>& agents)
{
    if (_scheduledActions.size() != agents.size())
    {
        _scheduledActions.assign(agents.size(), {});
    }
    else
    {
        for (auto& scheduledAction : _scheduledActions)
        {
            if (scheduledAction.highLevelAction == Action::WAIT
                || scheduledAction.lowLevelAction == Action::MOVE_FORWARD)
            {
                scheduledAction.highLevelAction = std::nullopt;
            }
            scheduledAction.lowLevelAction = std::nullopt;
        }
    }

    _inCurrentChain.assign(agents.size(), false);
    _cellInfoMap.clear();

    for (const auto* agent : agents)
    {
        _cellInfoMap[agent->currentPosition.locationIndex].currentAgent = agent;
    }
}

Pibt::PibtResult Pibt::pibt(const Agent& agent)
{
    InCurrentChainGuard inCurrentChainGuard(*this, agent);

    auto& scheduledAction = _scheduledActions[agent.id];
    if (scheduledAction.highLevelAction && scheduledAction.lowLevelAction)
    {
        return scheduledAction.highLevelAction.value() == Action::WAIT        ? UNAVAILABLE
             : scheduledAction.lowLevelAction.value() == Action::MOVE_FORWARD ? READY
                                                                              : IN_PROGRESS;
    }

    if (scheduledAction.highLevelAction)
    {
        AgentPosition successor{};
        ASH_TERMINATE_UNLESS(_successorGenerator.generateNeighbor(agent.currentPosition,
                                                                  *scheduledAction.highLevelAction,
                                                                  successor),
                             "Invalid HLA");
        auto result = tryTakeAction(agent, successor, *scheduledAction.highLevelAction);
        if (result != UNAVAILABLE)
        {
            return result;
        }
        std::cout << "Could not follow up on HLA. This should not happen." << std::endl;
    }
    else
    {
        for (const auto& [successor, _, action] : getPrioritizedActions(agent))
        {
            PibtResult pibtNext = tryTakeAction(agent, successor, action);
            if (pibtNext != UNAVAILABLE)
            {
                return pibtNext;
            }
        }
    }
    auto& thisCellInfo = _cellInfoMap[agent.currentPosition.locationIndex];
    thisCellInfo.claimedBy = &agent;
    scheduledAction.highLevelAction = scheduledAction.lowLevelAction = Action::WAIT;
    return UNAVAILABLE;
}

Pibt::PibtResult Pibt::tryTakeAction(const Agent& agent,
                                     const AgentPosition& successor,
                                     Action highLevelAction)
{
    auto& successorInfo = _cellInfoMap[successor.locationIndex];
    if (successorInfo.claimedBy)
    {
        return UNAVAILABLE;
    }

    if (successorInfo.currentAgent && _inCurrentChain[successorInfo.currentAgent->id])
    {
        return UNAVAILABLE;
    }

    PibtResult pibtNext = UNAVAILABLE;
    if (!successorInfo.currentAgent
        || (pibtNext = pibt(*successorInfo.currentAgent)) != UNAVAILABLE)
    {
        auto& scheduledAction = _scheduledActions[agent.id];
        scheduledAction.highLevelAction = highLevelAction;
        scheduledAction.lowLevelAction = nextLowLevelAction(agent.currentPosition, highLevelAction);
        if (pibtNext == IN_PROGRESS && *scheduledAction.lowLevelAction == Action::MOVE_FORWARD)
        {
            scheduledAction.lowLevelAction = Action::WAIT;
        }
        successorInfo.claimedBy = &agent;
        return *scheduledAction.lowLevelAction == Action::MOVE_FORWARD ? READY : IN_PROGRESS;
    }

    return UNAVAILABLE;
}

std::vector<Pibt::PrioritizedAction> Pibt::getPrioritizedActions(const Agent& agent) const
{
    std::vector<PrioritizedAction> prioritizedActions;
    prioritizedActions.reserve(_actionModel.getNumberOfActions());
    for (auto action : _actionModel)
    {
        if (auto prioritizedAction = getPrioritizedAction(agent, action))
        {
            prioritizedActions.push_back(*prioritizedAction);
        }
    }
    std::sort(prioritizedActions.begin(), prioritizedActions.end());
    return prioritizedActions;
}

std::optional<Pibt::PrioritizedAction> Pibt::getPrioritizedAction(const Agent& agent,
                                                                  Action highLevelAction) const
{
    PrioritizedAction prioritizedAction;
    prioritizedAction.action = highLevelAction;
    if (!_successorGenerator.generateNeighbor(agent.currentPosition,
                                              highLevelAction,
                                              prioritizedAction.successor))
    {
        return std::nullopt;
    }

    if (auto preferredAction = _actionRecommender.getPreferredAction(agent);
        preferredAction.has_value() && preferredAction.value() == highLevelAction)
    {
        prioritizedAction.fCost = std::numeric_limits<Cost>::min();
    }
    else
    {
        Cost hCost;
        if (auto errand = agent.getNextErrand())
        {
            hCost = _heuristic.calculateHeuristic(prioritizedAction.successor, *errand);
        }
        else
        {
            hCost = 0;
        }
        if (hCost == IHeuristic::UNREACHABLE)
        {
            return std::nullopt;
        }
        Cost actionCost = _costFunction.getActionCost(agent.currentPosition,
                                                      highLevelAction,
                                                      prioritizedAction.successor);
        prioritizedAction.fCost = hCost + actionCost;
    }
    return prioritizedAction;
}
