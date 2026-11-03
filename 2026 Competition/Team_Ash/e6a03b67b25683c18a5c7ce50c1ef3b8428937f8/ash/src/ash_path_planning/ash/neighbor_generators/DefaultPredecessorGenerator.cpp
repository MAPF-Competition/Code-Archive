#include "DefaultPredecessorGenerator.hpp"

#include "ash/common/Utils.hpp"

namespace ash {

DefaultPredecessorGenerator::DefaultPredecessorGenerator(const Map& map) : _map(map) {}

bool DefaultPredecessorGenerator::generateNeighbor(const AgentPosition& agentPosition,
                                                   Action action,
                                                   AgentPosition& neighbor) const
{
    switch (action)
    {
        case Action::WAIT:
            neighbor = agentPosition;
            return true;
        case Action::MOVE_FORWARD:
            if (auto backLocation = _map.getBackwardLocation(agentPosition.locationIndex,
                                                             agentPosition.orientation);
                backLocation != Map::NON_TRAVERSABLE_CELL)
            {
                neighbor = {backLocation, agentPosition.orientation};
                return true;
            }
            return false;
        case Action::ROTATE_LEFT:
            neighbor = {agentPosition.locationIndex, rotateRight(agentPosition.orientation)};
            return true;
        case Action::ROTATE_RIGHT:
            neighbor = {agentPosition.locationIndex, rotateLeft(agentPosition.orientation)};
            return true;
        case Action::MOVE_EAST:
        case Action::MOVE_SOUTH:
        case Action::MOVE_WEST:
        case Action::MOVE_NORTH:
            ASH_TERMINATE_UNLESS(false, "Cannot generate single predecessor for " << action);
        default:
            ASH_TERMINATE_UNLESS(false, "Unknown action: " << static_cast<int>(action));
    }
}
}
