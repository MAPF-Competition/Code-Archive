

#include "Optimizer.hpp"

#include <algorithm>

#include <ash/common/AshError.hpp>

using namespace ash::scheduling;

Optimizer::Optimizer(const IHeuristic& heuristic,
                     size_t sampleSize,
                     size_t staleRunsEarlyExit,
                     size_t seed)
    : _heuristic(heuristic)
    , _sampleSize(sampleSize)
    , _staleIterationsEarlyExit(staleRunsEarlyExit)
    , _rng(seed)
    , _currentCost(0)
    , _minCost(std::numeric_limits<Cost>::max())
{}

void Optimizer::optimize(const std::vector<Agent>& agents,
                         std::unordered_map<int, Task>& tasks,
                         Deadline deadline)
{
    auto start = Clock::now();
    _bestAssignment.assign(agents.size(), -1);
    _minCost = std::numeric_limits<Cost>::max();

    _currentCost = 0;
    setupAgents(agents);
    setupTasks(tasks);
    initialSolution();

    if (_assignedAgents.empty() || (_assignedAgents.size() == 1 && _notAssignedTasks.empty()))
    {
        return;
    }

    thresholdAcceptance(deadline);
    checkBestAssignment();

    _elapsedSeconds = std::chrono::duration<double>(Clock::now() - start).count();
}

int Optimizer::getAssignedTaskId(AgentId agentId) const
{
    return _bestAssignment[agentId];
}

ash::Cost Optimizer::getCost() const
{
    return _minCost;
}

double Optimizer::getElapsedSeconds() const
{
    return _elapsedSeconds;
}

const std::vector<int>& Optimizer::getBestAssignment() const
{
    return _bestAssignment;
}

void Optimizer::setupAgents(const std::vector<Agent>& agents)
{
    _assignedAgents.clear();
    _notAssignedAgents.clear();

    _assignedAgents.reserve(agents.size());
    _notAssignedAgents.reserve(agents.size());

    for (auto& agent : agents)
    {
        if (agent.currentTask && agent.currentTask->isStarted())
        {
            _bestAssignment[agent.id] = agent.currentTask->getId();
        }
        else if (agent.currentTask)
        {
            _assignedAgents.push_back({&agent, agent.currentTask});
            _currentCost += getAssignmentCost(agent, agent.currentTask);
        }
        else
        {
            _notAssignedAgents.push_back(&agent);
        }
    }
}

void Optimizer::setupTasks(const std::unordered_map<int, Task>& tasks)
{
    _assignedTasks.clear();
    _notAssignedTasks.clear();

    _assignedTasks.reserve(tasks.size());
    _notAssignedTasks.reserve(tasks.size());

    for (const auto& [_, task] : tasks)
    {
        if (task.isStarted())
        {
            continue;
        }
        if (task.getAssignedAgent())
        {
            _assignedTasks.push_back({&task, task.getAssignedAgent()});
        }
        else
        {
            _notAssignedTasks.push_back(&task);
        }
    }
}

void Optimizer::initialSolution()
{
    while (!_notAssignedAgents.empty() && !_notAssignedTasks.empty())
    {
        const Agent* agent = _notAssignedAgents.back();
        _notAssignedAgents.pop_back();
        auto [assignmentCost, taskIdx] = sampleMinAssignmentCost(*agent);
        const Task* task = popNotAssignedTask(taskIdx);
        _assignedAgents.push_back({agent, task});
        _currentCost += assignmentCost;
    }
    checkBestAssignment();
}

std::pair<ash::Cost, size_t> Optimizer::sampleMinAssignmentCost(const Agent& agent)
{
    size_t selectedTaskIdx = 0;
    Cost minAssignmentCost = std::numeric_limits<Cost>::max();
    size_t sampleCount = std::min(_sampleSize, _notAssignedTasks.size());
    for (size_t i = 0; i < sampleCount; ++i)
    {
        std::uniform_int_distribution<size_t> distribution(i, _notAssignedTasks.size() - 1);
        size_t taskIdx = distribution(_rng);
        std::swap(_notAssignedTasks[i], _notAssignedTasks[taskIdx]);
        Cost assignmentCost = getAssignmentCost(agent, _notAssignedTasks[i]);
        if (assignmentCost < minAssignmentCost)
        {
            minAssignmentCost = assignmentCost;
            selectedTaskIdx = i;
        }
    }
    return {minAssignmentCost, selectedTaskIdx};
}

ash::Cost Optimizer::getAssignmentCost(const Agent& agent, const Task* task) const
{
    if (task == nullptr)
    {
        return 0;
    }
    return task->getIntrinsicCost()
         + _heuristic.calculateHeuristic(agent.currentPosition, task->getInitialGoal());
}

const ash::Task* Optimizer::popNotAssignedTask(size_t taskIdx)
{
    std::swap(_notAssignedTasks[taskIdx], _notAssignedTasks.back());
    const Task* task = _notAssignedTasks.back();
    _notAssignedTasks.pop_back();
    return task;
}

size_t Optimizer::getRandomAgentAssignmentIdx() const
{
    std::uniform_int_distribution<size_t> unif(0, _assignedAgents.size() - 1);
    return unif(_rng);
}

size_t Optimizer::getRandomAgentAssignmentIdx(size_t excludeIdx) const
{
    std::uniform_int_distribution<size_t> unif(0, _assignedAgents.size() - 2);
    size_t idx = unif(_rng);
    if (idx >= excludeIdx)
    {
        ++idx;
    }
    return idx;
}

Optimizer::Operation Optimizer::getRandomAssignmentOperation() const
{
    std::uniform_int_distribution<size_t> taskDist(0, _notAssignedTasks.size() - 1);

    size_t i = getRandomAgentAssignmentIdx();
    AssignTaskOperation operation{i, taskDist(_rng)};

    const AgentAssignment& assignment = _assignedAgents[operation.agentAssignmentIdx];
    const Agent& agent = *assignment.agent;
    const Task* oldTask = assignment.assignedTask;
    const Task* newTask = _notAssignedTasks[operation.taskIdx];

    Cost costAfterOperation =
        _currentCost + getAssignmentCost(agent, newTask) - getAssignmentCost(agent, oldTask);

    return Operation{operation, costAfterOperation};
}

Optimizer::Operation Optimizer::getRandomSwapOperation() const
{
    size_t agentAssignmentIdx1 = getRandomAgentAssignmentIdx();
    size_t agentAssignmentIdx2 = getRandomAgentAssignmentIdx(agentAssignmentIdx1);
    SwapTasksOperation operation{agentAssignmentIdx1, agentAssignmentIdx2};

    const AgentAssignment& assignment1 = _assignedAgents[operation.agentAssignmentIdx1];
    const Agent& agent1 = *assignment1.agent;
    const AgentAssignment& assignment2 = _assignedAgents[operation.agentAssignmentIdx2];
    const Agent& agent2 = *assignment2.agent;
    const Task* task1 = assignment1.assignedTask;
    const Task* task2 = assignment2.assignedTask;

    Cost costAfterOperation = _currentCost + getAssignmentCost(agent1, task2)
                            + getAssignmentCost(agent2, task1) - getAssignmentCost(agent1, task1)
                            - getAssignmentCost(agent2, task2);

    return Operation{operation, costAfterOperation};
}

Optimizer::Operation Optimizer::getRandomOperation() const
{
    size_t nSwapOperations = _assignedAgents.size() * (_assignedAgents.size() - 1) / 2;
    size_t nAssignOperations = _assignedAgents.size() * _notAssignedTasks.size();

    double pSwap = static_cast<double>(nSwapOperations)
                 / static_cast<double>(nSwapOperations + nAssignOperations);

    std::bernoulli_distribution swapDist(pSwap);

    return swapDist(_rng) ? getRandomSwapOperation() : getRandomAssignmentOperation();
}

void Optimizer::apply(const Operation& operation)
{
    std::visit([this](const auto& innerOp) { apply(innerOp); }, operation.operation);
    _currentCost = operation.costAfterOperation;
}

void Optimizer::apply(const SwapTasksOperation& operation)
{
    std::swap(_assignedAgents[operation.agentAssignmentIdx1].assignedTask,
              _assignedAgents[operation.agentAssignmentIdx2].assignedTask);
}

void Optimizer::apply(const AssignTaskOperation& operation)
{
    std::swap(_assignedAgents[operation.agentAssignmentIdx].assignedTask,
              _notAssignedTasks[operation.taskIdx]);
}

// bool Optimizer::accept(double costDiff, size_t iteration) const
// {
//     if (costDiff < 0)
//     {
//         return true;
//     }
//     return false;
//     double temperature = 1.0 - static_cast<double>(iteration) / _nIterationsPerRun;
//     double relError = costDiff / std::max<double>(_currentCost, 1);
//     bool result = relError < _acceptanceThreshold * temperature;
//     return result;
// }

bool Optimizer::checkBestAssignment()
{
    static constexpr bool SANITY_CHECK = false;

    if (_currentCost >= _minCost)
    {
        return false;
    }

    for (auto [agent, task] : _assignedAgents)
    {
        _bestAssignment[agent->id] = task->getId();
    }
    _minCost = _currentCost;

    if constexpr (SANITY_CHECK)
    {
        Cost calculatedCost = 0;
        for (auto [agent, task] : _assignedAgents)
        {
            calculatedCost += getAssignmentCost(*agent, task);
        }
        ASH_TERMINATE_UNLESS(calculatedCost == _currentCost, "Something went wrong");
    }

    return true;
}

void Optimizer::thresholdAcceptance(Deadline deadline)
{
    static constexpr size_t N_ITERATIONS_TIME_CHECK = 200;
    size_t nIterationsWithoutImprovement = 0;
    size_t n = 0;
    while (Clock::now() < deadline)
    {
        for (size_t i = 0; i < N_ITERATIONS_TIME_CHECK; i++)
        {
            ++n;
            Operation operation = getRandomOperation();
            if (operation.costAfterOperation < _currentCost)
            {
                apply(operation);
                nIterationsWithoutImprovement = 0;
            }
            else
            {
                if (++nIterationsWithoutImprovement >= _staleIterationsEarlyExit)
                {
                    return;
                }
            }
        }
    }
}
