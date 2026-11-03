#pragma once
#include "ash/common/ActionModel.hpp"
#include "ash/common/AgentPosition.hpp"
#include "ash/common/Map.hpp"
#include "ash/common/Roadmap.hpp"
#include "ash/neighbor_generators/INeighborGenerator.hpp"

namespace ash {

class CongestionMonitor
{
public:
    CongestionMonitor(const Map& map, unsigned agentNeighborhood);
    AgentId getRunnerAt(TraversableCellIndex cell) const;
    void addAgent(TraversableCellIndex cell, AgentId agentId);
    void aggregate(const CongestionMonitor& other);
    unsigned operator[](TraversableCellIndex cell) const;
    void reset();
    unsigned getMaxCongestion() const;

private:
    struct Node
    {
        unsigned runIndex;
        Cost distance;
    };

    const Map& _map;
    std::vector<Node> _nodes;
    std::vector<AgentId> _runnerMap;
    std::vector<Cost> _congestionMap;
    unsigned _agentNeighborhood;
    unsigned _runIndex = 0;
};

}
