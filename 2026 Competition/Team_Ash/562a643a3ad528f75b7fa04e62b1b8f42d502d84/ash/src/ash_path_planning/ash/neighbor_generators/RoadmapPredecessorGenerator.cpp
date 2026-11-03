#include "RoadmapPredecessorGenerator.hpp"

#include "ash/common/Utils.hpp"

namespace ash {

RoadmapPredecessorGenerator::RoadmapPredecessorGenerator(const Map& map, const Roadmap& roadmap)
    : _defaultPredecessorGenerator(map)
    , _roadmap(roadmap)
{}

bool RoadmapPredecessorGenerator::generateNeighbor(const AgentPosition& agentPosition,
                                                   Action action,
                                                   AgentPosition& neighbor) const
{
    if (!_defaultPredecessorGenerator.generateNeighbor(agentPosition, action, neighbor))
    {
        return false;
    }
    return agentPosition.locationIndex == neighbor.locationIndex
        || _roadmap.isOutDirectionAllowed(neighbor.locationIndex, neighbor.orientation);
}
}
