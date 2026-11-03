#include "RoadmapSuccessorGenerator.hpp"

namespace ash {

RoadmapSuccessorGenerator::RoadmapSuccessorGenerator(const Map& map, const Roadmap& roadmap)
    : _defaultSuccessorGenerator(map)
    , _roadmap(roadmap)
{}

bool RoadmapSuccessorGenerator::generateNeighbor(const AgentPosition& agentPosition,
                                                 Action action,
                                                 AgentPosition& neighbor) const
{
    if (!_defaultSuccessorGenerator.generateNeighbor(agentPosition, action, neighbor))
    {
        return false;
    }

    return agentPosition.locationIndex == neighbor.locationIndex
        || _roadmap.isOutDirectionAllowed(agentPosition.locationIndex, neighbor.orientation);
}
}
