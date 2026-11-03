

#pragma once
#include <ash/common/AgentPosition.hpp>
#include <ash/common/Map.hpp>

#include "HeuristicBase.hpp"

namespace ash {
class ManhattanHeuristic : public HeuristicBase
{
public:
    explicit ManhattanHeuristic(const Map& map);
    Cost calculateHeuristic(const AgentPosition& agentPosition,
                            TraversableCellIndex goal) const override;
    size_t getMemoryUsage() const override;

private:
    const Map& _map;
};
}
