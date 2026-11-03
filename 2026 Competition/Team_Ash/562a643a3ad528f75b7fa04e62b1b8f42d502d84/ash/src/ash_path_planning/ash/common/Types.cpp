#include "Types.hpp"

#include "AshError.hpp"

namespace ash {

std::ostream& operator<<(std::ostream& os, const Orientation& orientation)
{
    switch (orientation)
    {
        case Orientation::EAST:
            return os << "EAST";
        case Orientation::SOUTH:
            return os << "SOUTH";
        case Orientation::WEST:
            return os << "WEST";
        case Orientation::NORTH:
            return os << "NORTH";
        default:
            ASH_TERMINATE_UNLESS(false, "Unknown orientation: " << static_cast<int>(orientation));
    }
}

std::ostream& operator<<(std::ostream& os, const Coordinates& coordinates)
{
    return os << '{' << coordinates.row << ", " << coordinates.col << '}';
}

std::ostream& operator<<(std::ostream& os, Action action)
{
    switch (action)
    {
        case Action::WAIT:
            return os << "WAIT";
        case Action::MOVE_FORWARD:
            return os << "MOVE_FORWARD";
        case Action::ROTATE_LEFT:
            return os << "ROTATE_LEFT";
        case Action::ROTATE_RIGHT:
            return os << "ROTATE_RIGHT";
        case Action::MOVE_EAST:
            return os << "MOVE_EAST";
        case Action::MOVE_SOUTH:
            return os << "MOVE_SOUTH";
        case Action::MOVE_WEST:
            return os << "MOVE_WEST";
        case Action::MOVE_NORTH:
            return os << "MOVE_NORTH";
        default:
            ASH_TERMINATE_UNLESS(false, "Unknown action: " << static_cast<int>(action));
    }
}

std::ostream& operator<<(std::ostream& os, SearchResult searchResult)
{
    switch (searchResult)
    {
        case SearchResult::FOUND:
            return os << "FOUND";
        case SearchResult::NOT_FOUND:
            return os << "NOT_FOUND";
        case SearchResult::TIMEOUT:
            return os << "TIMEOUT";
        default:
            ASH_TERMINATE_UNLESS(false,
                                 "Unknown search result: " << static_cast<int>(searchResult));
    }
}

}
