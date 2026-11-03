

#pragma once
#include <random>
#include <unordered_map>
#include <variant>

#include <ash/common/Agent.hpp>
#include <ash/heuristics/IHeuristic.hpp>

namespace ash::scheduling {

class Optimizer
{
public:
    explicit Optimizer(const IHeuristic& heuristic,
                       size_t sampleSize = 20,
                       size_t staleRunsEarlyExit = 1000,
                       size_t seed = 0);
    void optimize(const std::vector<Agent>& agents,
                  std::unordered_map<int, Task>& tasks,
                  Deadline deadline = Deadline::max());
    int getAssignedTaskId(AgentId agentId) const;
    Cost getCost() const;
    double getElapsedSeconds() const;
    const std::vector<int>& getBestAssignment() const;

private:
    using Rng = std::mt19937_64;

    struct AgentAssignment
    {
        const Agent* agent = nullptr;
        const Task* assignedTask = nullptr;
    };

    struct TaskAssignment
    {
        const Task* task = nullptr;
        const Agent* assignedAgent = nullptr;
    };

    struct SwapTasksOperation
    {
        size_t agentAssignmentIdx1 = 0;
        size_t agentAssignmentIdx2 = 0;
    };

    struct AssignTaskOperation
    {
        size_t agentAssignmentIdx = 0;
        size_t taskIdx = 0;
    };

    struct Operation
    {
        std::variant<SwapTasksOperation, AssignTaskOperation> operation;
        Cost costAfterOperation;
    };

    void setupAgents(const std::vector<Agent>& agents);
    void setupTasks(const std::unordered_map<int, Task>& tasks);
    void initialSolution();
    std::pair<Cost, size_t> sampleMinAssignmentCost(const Agent& agent);
    Cost getAssignmentCost(const Agent& agent, const Task* task) const;
    const Task* popNotAssignedTask(size_t taskIdx);

    size_t getRandomAgentAssignmentIdx() const;
    size_t getRandomAgentAssignmentIdx(size_t excludeIdx) const;
    Operation getRandomAssignmentOperation() const;
    Operation getRandomSwapOperation() const;
    Operation getRandomOperation() const;
    void apply(const Operation& operation);
    void apply(const SwapTasksOperation& operation);
    void apply(const AssignTaskOperation& operation);

    bool checkBestAssignment();
    void thresholdAcceptance(Deadline deadline);

    const IHeuristic& _heuristic;
    mutable Rng _rng;

    size_t _sampleSize;
    size_t _staleIterationsEarlyExit;
    Deadline _deadline;

    double _elapsedSeconds = 0;

    std::vector<AgentAssignment> _assignedAgents;
    std::vector<const Agent*> _notAssignedAgents;

    std::vector<TaskAssignment> _assignedTasks;
    std::vector<const Task*> _notAssignedTasks;

    Cost _currentCost;
    Cost _minCost;
    std::vector<int> _bestAssignment;
};

}
