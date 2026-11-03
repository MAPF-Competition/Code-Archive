#include "PlanConversions.hpp"

#include <map>

#include <ash/neighbor_generators/INeighborGenerator.hpp>

#include "AgentPosition.hpp"
#include "Utils.hpp"

namespace ash {

Action nextLowLevelAction(const AgentPosition& agentPosition, Action highLevelAction)
{
    if (highLevelAction == Action::WAIT)
    {
        return Action::WAIT;
    }

    Orientation actionOrientation = getActionOrientation(highLevelAction);
    int turns = getNumberOfTurns(agentPosition.orientation, actionOrientation);
    
    if (turns > 0)
    {
        return Action::ROTATE_RIGHT;
    }
    if (turns < 0)
    {
        return Action::ROTATE_LEFT;
    }
    return Action::MOVE_FORWARD;
}

void convertSingleActionToRotationalActionModel(const AgentPosition& currentPosition,
                                                Action action,
                                                Plan& convertedPlan,
                                                bool addPadding)
{
    Orientation actionOrientation;
    switch (action)
    {
        case Action::WAIT:
        case Action::MOVE_FORWARD:
        case Action::ROTATE_LEFT:
        case Action::ROTATE_RIGHT:
            convertedPlan.push_back(action);
            if (addPadding)
            {
                convertedPlan.push_back(Action::WAIT);
                convertedPlan.push_back(Action::WAIT);
            }
            return;
        case Action::MOVE_EAST:
            actionOrientation = Orientation::EAST;
            break;
        case Action::MOVE_SOUTH:
            actionOrientation = Orientation::SOUTH;
            break;
        case Action::MOVE_WEST:
            actionOrientation = Orientation::WEST;
            break;
        case Action::MOVE_NORTH:
            actionOrientation = Orientation::NORTH;
            break;
        default:
            ASH_TERMINATE_UNLESS(false, "Unknown action");
    }
    int turns = getNumberOfTurns(currentPosition.orientation, actionOrientation);
    while (turns > 0)
    {
        convertedPlan.push_back(Action::ROTATE_RIGHT);
        --turns;
    }
    while (turns < 0)
    {
        convertedPlan.push_back(Action::ROTATE_LEFT);
        ++turns;
    }
    if (addPadding)
    {
        while (convertedPlan.size() % 3 != 2)
        {
            convertedPlan.push_back(Action::WAIT);
        }
    }
    convertedPlan.push_back(Action::MOVE_FORWARD);
}

Plan convertToRotationalActionModel(const INeighborGenerator& neighborGenerator,
                                    const AgentPosition& initialPosition,
                                    const Plan& plan,
                                    bool addPadding)
{
    Plan converted;
    converted.reserve(3 * plan.size());
    auto currentPosition = initialPosition;
    for (auto action : plan)
    {
        convertSingleActionToRotationalActionModel(currentPosition, action, converted, addPadding);
        ASH_TERMINATE_UNLESS(
            neighborGenerator.generateNeighbor(currentPosition, action, currentPosition),
            "Cannot generate successor");
    }
    return converted;
}

std::vector<AgentPosition> computeTrajectory(const INeighborGenerator& neighborGenerator,
                                             const AgentPosition& initialPosition,
                                             const Plan& plan)
{
    std::vector<AgentPosition> trajectory;
    trajectory.reserve(plan.size() + 1);
    AgentPosition currPosition = initialPosition;
    trajectory.push_back(currPosition);
    for (auto action : plan)
    {
        ASH_TERMINATE_UNLESS(neighborGenerator.generateNeighbor(currPosition, action, currPosition),
                             "Illegal action");
        trajectory.push_back(currPosition);
    }
    return trajectory;
}
}
