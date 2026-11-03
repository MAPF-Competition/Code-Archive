#include "DefaultCostFunction.hpp"

#include "ash/common/Utils.hpp"

namespace ash {

Cost DefaultCostFunction::getActionCost(const AgentPosition& src,
                                        Action action,
                                        const AgentPosition& dst) const
{
    switch (action)
    {
        case Action::WAIT:
            return 1;
        case Action::MOVE_FORWARD:
            return 1;
        case Action::ROTATE_LEFT:
            return 1;
        case Action::ROTATE_RIGHT:
            return 1;
        case Action::MOVE_EAST:
        case Action::MOVE_SOUTH:
        case Action::MOVE_WEST:
        case Action::MOVE_NORTH:
            return 1 + std::abs(getNumberOfTurns(src.orientation, dst.orientation));
        default:
            ASH_TERMINATE_UNLESS(false, "Unknown action: " << static_cast<int>(action));
    }
}
}
