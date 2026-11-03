#pragma once
#include <ash/precomputation/CellPriorityTable.hpp>

#include "ash/common/Agent.hpp"
#include "ash/common/MotionField.hpp"
#include "ash/common/Roadmap.hpp"
#include "ash/cost_functions/ICostFunction.hpp"
#include "ash/heuristics/IHeuristic.hpp"
#include "ash/neighbor_generators/INeighborGenerator.hpp"
#include "ash/search_algorithms/AStar.hpp"
#include "ash/traffic/TrafficMonitor.hpp"
#include "Pibt.hpp"
#include "TrafficPlanner.hpp"

namespace ash::traffic_planner {

struct Configuration
{
    const Roadmap* roadmap = nullptr;
    size_t nActionsToSchedule = 10;
    size_t trafficPlannerHorizon = 64;
    size_t trafficPlannerNBlocks = 10;
    size_t nAgents = 0;
    bool recomputePathsEachTime = true;
};

class Algorithm
{
public:
    Algorithm(const Map& map, const Configuration& config, const IHeuristic& heuristic);
    void schedule(std::vector<Agent>& agents) const;
    double getElapsedSeconds() const;

private:
    std::vector<Agent*> getPrioritizedAgents(std::vector<Agent>& agents) const;
    void updatePriorities(std::vector<Agent*>& agents) const;
    void updateAgents(std::vector<Agent>& agents) const;

    const Map& _map;

    Configuration _config;

    ActionModel _actionModel;
    INeighborGeneratorPtr _neighborGenerator;
    const IHeuristic& _heuristic;

    CellPriorityTable _cellPriorityTable;
    TrafficPlannerPtr _trafficPlanner;
    PibtPtr _pibt;
    mutable double _elapsedSeconds = 0;
};

}
