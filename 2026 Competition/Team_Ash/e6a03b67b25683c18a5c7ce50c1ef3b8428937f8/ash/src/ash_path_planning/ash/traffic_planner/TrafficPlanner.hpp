#pragma once
#include <array>
#include <random>
#include <unordered_map>

#include "ash/common/Agent.hpp"
#include "ash/common/AgentPosition.hpp"
#include "ash/common/Roadmap.hpp"
#include "ash/common/Types.hpp"
#include "ash/cost_functions/TrafficCostFunction.hpp"
#include "ash/search_algorithms/AStar.hpp"
#include "ash/traffic/TrafficMonitor.hpp"
#include "IActionRecommender.hpp"

namespace ash {
class Map;
}
namespace ash::traffic_planner {

class TrafficPlanner : public IActionRecommender
{
public:
    struct PrioritizedAction
    {
        Cost cost;
        Action action;
    };

    TrafficPlanner(const Map& map,
                   const ActionModel& actionModel,
                   const INeighborGenerator& successorGenerator,
                   const IHeuristic& heuristic,
                   size_t nAgents,
                   size_t horizon,
                   size_t nBlocks = 10);

    void reset();
    void reset(const std::vector<Agent*>& agents);
    void update(const std::vector<Agent*>& agents);
    MaybeAction getPreferredAction(const Agent& agent) const override;
    const TrafficMonitor& getTrafficMonitor() const;
    const ICostFunction& getCostFunction() const;

private:
    struct CachedPlan
    {
        std::vector<AgentPosition> lastTrajectory;
        size_t currentPositionIndex = 0;
        Plan lastPlan;
        TraversableCellIndex goal = Map::NON_TRAVERSABLE_CELL;

        void reset();
        bool isOnTrack(const Agent& agent) const;
        void update(const Agent& agent);
    };

    struct Partition
    {
        Partition(size_t nAgents);

        std::vector<const Agent*> agentsOnTrack;
        std::vector<const Agent*> agentsNotOnTrack;
    };

    void updateCache(const std::vector<Agent*>& agents);
    void initPartition(const std::vector<Agent*>& agents);
    void initMonitor();
    void planSingleAgent(const Agent& agent, size_t threadId);
    void planBlock(size_t begin, size_t end);

    const Map& _map;
    const ActionModel& _actionModel;
    const INeighborGenerator& _successorGenerator;
    const IHeuristic& _heuristic;

    TrafficMonitor _trafficMonitor;
    TrafficCostFunction _costFunction;

    std::vector<AStar> _searchAlgos;

    std::vector<CachedPlan> _cachedPlans;
    Partition _currentPartition;
    size_t _horizon;
    size_t _nBlocks;
};

using TrafficPlannerPtr = std::unique_ptr<TrafficPlanner>;

}
