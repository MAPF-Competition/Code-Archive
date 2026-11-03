#include "ManhattanHeuristic.hpp"

namespace ash {

ManhattanHeuristic::ManhattanHeuristic(const Map& map)
    : HeuristicBase("ManhattanHeuristic")
    , _map(map)
{}

Cost ManhattanHeuristic::calculateHeuristic(const AgentPosition& agentPosition,
                                            TraversableCellIndex goal) const
{
    auto [row, col] = _map.unravel(agentPosition.locationIndex);
    auto [rowGoal, colGoal] = _map.unravel(goal);
    return std::abs(static_cast<int>(rowGoal) - static_cast<int>(row))
         + std::abs(static_cast<int>(colGoal) - static_cast<int>(col));
}

size_t ManhattanHeuristic::getMemoryUsage() const
{
    return sizeof(*this);
}
}
