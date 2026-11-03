#include "DefaultSuccessorGenerator.hpp"

#include "ash/common/Utils.hpp"

namespace ash {

DefaultSuccessorGenerator::DefaultSuccessorGenerator(const Map& map) : _map(map) {}

bool DefaultSuccessorGenerator::generateNeighbor(const AgentPosition& agentPosition,
                                                 Action action,
                                                 AgentPosition& neighbor) const
{
    Orientation advanceDir{};
    switch (action)
    {
        case Action::WAIT:
            neighbor = agentPosition;
            return true;
        case Action::MOVE_FORWARD:
            advanceDir = agentPosition.orientation;
            break;
        case Action::ROTATE_LEFT:
            neighbor = {agentPosition.locationIndex, rotateLeft(agentPosition.orientation)};
            return true;
        case Action::ROTATE_RIGHT:
            neighbor = {agentPosition.locationIndex, rotateRight(agentPosition.orientation)};
            return true;
        case Action::MOVE_EAST:
            advanceDir = Orientation::EAST;
            break;
        case Action::MOVE_SOUTH:
            advanceDir = Orientation::SOUTH;
            break;
        case Action::MOVE_WEST:
            advanceDir = Orientation::WEST;
            break;
        case Action::MOVE_NORTH:
            advanceDir = Orientation::NORTH;
            break;
        default:
            ASH_TERMINATE_UNLESS(false, "Unknown action: " << static_cast<int>(action));
    }
    TraversableCellIndex nextLocation =
        _map.getForwardLocation(agentPosition.locationIndex, advanceDir);
    if (nextLocation != Map::NON_TRAVERSABLE_CELL)
    {
        neighbor = {nextLocation, advanceDir};
        return true;
    }
    return false;
}

}
