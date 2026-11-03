#pragma once
#include "ash/common/Map.hpp"
#include "ash/common/Roadmap.hpp"
#include "DefaultPredecessorGenerator.hpp"
#include "INeighborGenerator.hpp"

namespace ash {

class RoadmapPredecessorGenerator : public INeighborGenerator
{
public:
    RoadmapPredecessorGenerator(const Map& map, const Roadmap& roadmap);
    bool generateNeighbor(const AgentPosition& agentPosition,
                          Action action,
                          AgentPosition& neighbor) const override;

private:
    DefaultPredecessorGenerator _defaultPredecessorGenerator;
    const Roadmap& _roadmap;
};

}
