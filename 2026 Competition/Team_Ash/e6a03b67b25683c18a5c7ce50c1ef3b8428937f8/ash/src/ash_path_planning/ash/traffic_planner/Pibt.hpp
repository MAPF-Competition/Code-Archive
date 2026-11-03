#pragma once
#include "ash/common/Agent.hpp"
#include "IActionRecommender.hpp"
#include "TrafficPlanner.hpp"

namespace ash::traffic_planner {

class Pibt
{
public:
    using MaybeAction = std::optional<Action>;

    explicit Pibt(const Map& map,
                  const ActionModel& actionModel,
                  const INeighborGenerator& neighborGenerator,
                  const IHeuristic& heuristic,
                  const IActionRecommender& actionRecommender);
    void schedule(const std::vector<Agent*>& agents);
    void reset();
    Action getScheduledAction(AgentId agentId) const;

private:
    class InCurrentChainGuard;

    struct CellInfo
    {
        const Agent* currentAgent = nullptr;
        const Agent* claimedBy = nullptr;
    };

    struct PrioritizedAction
    {
        AgentPosition successor;
        Cost fCost;
        Action action;

        bool operator<(const PrioritizedAction& other) const;
    };

    struct ScheduledAction
    {
        MaybeAction highLevelAction;
        MaybeAction lowLevelAction;
    };

    enum PibtResult
    {
        READY,
        IN_PROGRESS,
        UNAVAILABLE
    };

    void setup(const std::vector<Agent*>& agents);
    PibtResult pibt(const Agent& agent);
    PibtResult tryTakeAction(const Agent& agent,
                             const AgentPosition& successor,
                             Action highLevelAction);
    std::vector<PrioritizedAction> getPrioritizedActions(const Agent& agent) const;
    std::optional<PrioritizedAction> getPrioritizedAction(const Agent& agent,
                                                          Action highLevelAction) const;

    const Map& _map;
    const ActionModel& _actionModel;
    const INeighborGenerator& _successorGenerator;
    DefaultCostFunction _costFunction;
    const IHeuristic& _heuristic;
    const IActionRecommender& _actionRecommender;

    std::unordered_map<TraversableCellIndex, CellInfo> _cellInfoMap;
    std::vector<ScheduledAction> _scheduledActions;
    std::vector<bool> _inCurrentChain;
    bool _loopPreferredActionPath;
};

using PibtPtr = std::unique_ptr<Pibt>;

}
