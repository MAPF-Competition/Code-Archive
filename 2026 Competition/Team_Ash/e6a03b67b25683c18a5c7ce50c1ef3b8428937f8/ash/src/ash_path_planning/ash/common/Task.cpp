#include "Task.hpp"

#include <algorithm>

#include "Agent.hpp"
#include "AshError.hpp"

namespace ash {
Task::Task(int id,
           std::vector<TraversableCellIndex> goals,
           size_t nextGoalIndex,
           Cost intrinsicCost)
    : _goals(std::move(goals))
    , _indexNextGoal(nextGoalIndex)
    , _intrinsicCost(intrinsicCost)
    , _id(id)
{}

int Task::getId() const
{
    return _id;
}

TraversableCellIndex Task::getNextGoal() const
{
    ASH_TERMINATE_UNLESS(!isComplete(), "Cannot get next goal because task is complete");
    return _goals[_indexNextGoal];
}

TraversableCellIndex Task::getInitialGoal() const
{
    ASH_TERMINATE_UNLESS(!_goals.empty(), "Task doesn't have initial goal");
    return _goals.front();
}

TraversableCellIndex Task::getGoal(size_t idx) const
{
    return _goals[idx];
}

size_t Task::getNumberOfGoals() const
{
    return _goals.size();
}

std::vector<TraversableCellIndex> Task::getRemainingGoals() const
{
    std::vector<TraversableCellIndex> remainingGoals(_goals.size() - _indexNextGoal);
    remainingGoals.assign(_goals.begin() + _indexNextGoal, _goals.end());
    return remainingGoals;
}

size_t Task::getNumberOfRemainingGoals() const
{
    return _goals.size() - _indexNextGoal;
}

void Task::assignAgent(Agent* agent)
{
    _agent = agent;
}

Agent* Task::getAssignedAgent() const
{
    return _agent;
}

bool Task::step()
{
    _indexNextGoal = std::min(_indexNextGoal + 1, _goals.size());
    return isComplete();
}

bool Task::isComplete() const
{
    return _indexNextGoal >= _goals.size();
}

bool Task::isStarted() const
{
    return _indexNextGoal > 0;
}

void Task::setIntrinsicCost(Cost intrinsicCost)
{
    _intrinsicCost = intrinsicCost;
}

Cost Task::getIntrinsicCost() const
{
    return _intrinsicCost;
}
} // ash
