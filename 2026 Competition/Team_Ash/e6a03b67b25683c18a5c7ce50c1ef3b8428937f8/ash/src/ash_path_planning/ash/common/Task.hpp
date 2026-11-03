#pragma once
#include "Types.hpp"

namespace ash {
struct Agent;

class Task
{
public:
    Task(int id,
         std::vector<TraversableCellIndex> goals = {},
         size_t nextGoalIndex = 0,
         Cost intrinsicCost = 0);
    int getId() const;
    TraversableCellIndex getNextGoal() const;
    TraversableCellIndex getInitialGoal() const;
    TraversableCellIndex getGoal(size_t idx) const;
    size_t getNumberOfGoals() const;
    std::vector<TraversableCellIndex> getRemainingGoals() const;
    size_t getNumberOfRemainingGoals() const;
    void assignAgent(Agent* agent);
    Agent* getAssignedAgent() const;
    bool step();
    bool isComplete() const;
    bool isStarted() const;
    void setIntrinsicCost(Cost intrinsicCost);
    Cost getIntrinsicCost() const;

private:
    std::vector<TraversableCellIndex> _goals;
    size_t _indexNextGoal = 0;
    Agent* _agent = nullptr;
    Cost _intrinsicCost = 0;
    int _id;
};

} // ash
