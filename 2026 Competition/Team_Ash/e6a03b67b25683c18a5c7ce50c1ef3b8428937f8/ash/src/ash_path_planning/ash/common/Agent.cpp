#include "Agent.hpp"

using namespace ash;

bool Agent::tryUpdateErrand() const
{
    if (currentTask && !currentTask->isComplete()
        && currentPosition.locationIndex == currentTask->getNextGoal())
    {
        currentTask->step();
        return true;
    }
    return false;
}

std::optional<TraversableCellIndex> Agent::getNextErrand() const
{
    if (currentTask && !currentTask->isComplete())
    {
        return currentTask->getNextGoal();
    }
    return {};
}
