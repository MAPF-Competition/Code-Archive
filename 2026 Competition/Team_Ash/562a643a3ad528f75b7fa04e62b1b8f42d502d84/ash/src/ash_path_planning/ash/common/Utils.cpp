#include "Utils.hpp"

namespace ash {

size_t calculateEdgeIndex(TraversableCellIndex location, Orientation orientation)
{
    return static_cast<size_t>(location) * N_ORIENTATIONS + static_cast<size_t>(orientation);
}

Orientation getOppositeOrientation(Orientation orientation)
{
    switch (orientation)
    {
        case Orientation::EAST:
            return Orientation::WEST;
        case Orientation::SOUTH:
            return Orientation::NORTH;
        case Orientation::WEST:
            return Orientation::EAST;
        case Orientation::NORTH:
            return Orientation::SOUTH;
        default:
            ASH_TERMINATE_UNLESS(false,
                                 "Unexpected orientation value: " << static_cast<int>(orientation));
    }
}

Orientation rotateRight(Orientation orientation)
{
    switch (orientation)
    {
        case Orientation::EAST:
            return Orientation::SOUTH;
        case Orientation::SOUTH:
            return Orientation::WEST;
        case Orientation::WEST:
            return Orientation::NORTH;
        case Orientation::NORTH:
            return Orientation::EAST;
        default:
            ASH_TERMINATE_UNLESS(false,
                                 "Unexpected orientation value: " << static_cast<int>(orientation));
    }
}

Orientation rotateLeft(Orientation orientation)
{
    switch (orientation)
    {
        case Orientation::EAST:
            return Orientation::NORTH;
        case Orientation::SOUTH:
            return Orientation::EAST;
        case Orientation::WEST:
            return Orientation::SOUTH;
        case Orientation::NORTH:
            return Orientation::WEST;
        default:
            ASH_TERMINATE_UNLESS(false,
                                 "Unexpected orientation value: " << static_cast<int>(orientation));
    }
}

Orientation getActionOrientation(Action action)
{
    switch (action)
    {
        case Action::WAIT:
        case Action::MOVE_FORWARD:
        case Action::ROTATE_LEFT:
        case Action::ROTATE_RIGHT:
            ASH_TERMINATE_UNLESS(false, "No orientation associated");
        case Action::MOVE_EAST:
            return Orientation::EAST;
        case Action::MOVE_SOUTH:
            return Orientation::SOUTH;
        case Action::MOVE_WEST:
            return Orientation::WEST;
        case Action::MOVE_NORTH:
            return Orientation::NORTH;
    }
    ASH_TERMINATE_UNLESS(false, "Unexpected action value: " << static_cast<int>(action));
}

int getNumberOfTurns(Orientation orientation1, Orientation orientation2)
{
    static const int LUT[][4] = {{0, 1, 2, -1}, {-1, 0, 1, 2}, {2, -1, 0, 1}, {1, 2, -1, 0}};
    return LUT[static_cast<int>(orientation1)][static_cast<int>(orientation2)];
}

}
