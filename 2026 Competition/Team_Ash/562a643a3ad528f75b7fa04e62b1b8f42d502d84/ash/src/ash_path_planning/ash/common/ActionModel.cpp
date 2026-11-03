#include "ActionModel.hpp"

namespace ash {
ActionModel::ActionModel(Type type, bool waitAction)
{
    switch (type)
    {
        case FOUR_DIRECTIONS:
            _availableActions = {Action::MOVE_EAST,
                                 Action::MOVE_SOUTH,
                                 Action::MOVE_WEST,
                                 Action::MOVE_NORTH};
            break;
        case ROTATIONAL:
            _availableActions = {Action::MOVE_FORWARD, Action::ROTATE_RIGHT, Action::ROTATE_LEFT};
            break;
    }
    if (waitAction)
    {
        _availableActions.push_back(Action::WAIT);
    }
}

ActionModel::ActionModel(std::vector<Action>&& availableActions)
    : _availableActions(std::move(availableActions))
{}
}
