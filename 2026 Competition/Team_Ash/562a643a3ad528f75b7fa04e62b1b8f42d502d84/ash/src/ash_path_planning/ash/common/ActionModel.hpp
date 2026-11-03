#pragma once
#include <vector>

#include "Types.hpp"

namespace ash {

class ActionModel
{
public:
    enum Type
    {
        FOUR_DIRECTIONS,
        ROTATIONAL
    };

    using ConstIterator = std::vector<Action>::const_iterator;

    explicit ActionModel(Type type, bool waitAction = false);
    ConstIterator begin() const { return _availableActions.begin(); }
    ConstIterator end() const { return _availableActions.end(); }

    size_t getNumberOfActions() const { return _availableActions.size(); }

private:
    explicit ActionModel(std::vector<Action>&& availableActions);

    std::vector<Action> _availableActions;
};

}
