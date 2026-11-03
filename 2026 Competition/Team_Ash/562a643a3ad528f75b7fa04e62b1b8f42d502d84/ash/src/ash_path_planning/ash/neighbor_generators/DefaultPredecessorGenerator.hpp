#pragma once
#include "ash/common/Map.hpp"
#include "INeighborGenerator.hpp"

namespace ash {

class DefaultPredecessorGenerator : public INeighborGenerator
{
public:
    DefaultPredecessorGenerator(const Map& map);
    bool generateNeighbor(const AgentPosition& agentPosition,
                          Action action,
                          AgentPosition& neighbor) const override;

private:
    const Map& _map;
};

}
