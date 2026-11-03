#pragma once
#include "ash/common/Map.hpp"
#include "ash/common/Roadmap.hpp"
#include "DefaultSuccessorGenerator.hpp"
#include "INeighborGenerator.hpp"

namespace ash {

class RoadmapSuccessorGenerator : public INeighborGenerator
{
public:
    RoadmapSuccessorGenerator(const Map& map, const Roadmap& roadmap);
    bool generateNeighbor(const AgentPosition& agentPosition,
                          Action action,
                          AgentPosition& neighbor) const override;

private:
    DefaultSuccessorGenerator _defaultSuccessorGenerator;
    const Roadmap& _roadmap;
};

}
