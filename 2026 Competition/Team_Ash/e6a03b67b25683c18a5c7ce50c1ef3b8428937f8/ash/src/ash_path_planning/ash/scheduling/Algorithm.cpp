

#include "Algorithm.hpp"

#include <iostream>

#include <ash/common/Agent.hpp>
#include <ash/thread_pool/ThreadPool.hpp>

using namespace ash::scheduling;

Algorithm::Algorithm(const IHeuristic& heuristic, size_t seed)
    : _heuristic(heuristic)
    , _bestIdx(0)
    , _minCost(~0)
    , _elapsedSeconds(0)
{
    const auto& pool = ThreadPool::get();
    _optimizers.reserve(pool.getNumberOfThreads());
    for (size_t i = 0; i < pool.getNumberOfThreads(); ++i)
    {
        _optimizers.emplace_back(_heuristic, 20, 100000, seed * i);
    }
}

void Algorithm::schedule(std::vector<Agent>& agents,
                         std::unordered_map<int, Task>& tasks,
                         Deadline deadline)
{
    auto start = Clock::now();
    setIntrinsicCosts(tasks);
    auto& pool = ThreadPool::get();
    pool.enqueueLoop(0,
                     _optimizers.size(),
                     [this, &agents, &tasks, deadline](size_t i, size_t thread)
                     { _optimizers[i].optimize(agents, tasks, deadline); })
        .wait();
    finalize(agents, tasks);
    _elapsedSeconds = std::chrono::duration<double>(Clock::now() - start).count();
}

void Algorithm::schedule(std::vector<Agent>& agents,
                         std::unordered_map<int, Task>& tasks,
                         int timeoutMs)
{
    schedule(agents, tasks, Clock::now() + std::chrono::milliseconds(timeoutMs));
}

ash::Cost Algorithm::getCost() const
{
    return _minCost;
}

int Algorithm::getAssignedTaskId(AgentId agentId) const
{
    return _optimizers[_bestIdx].getAssignedTaskId(agentId);
}

double Algorithm::getElapsedSeconds() const
{
    return _elapsedSeconds;
}

const std::vector<int>& Algorithm::getBestAssignment() const
{
    return _optimizers[_bestIdx].getBestAssignment();
}

void Algorithm::setIntrinsicCosts(std::unordered_map<int, Task>& tasks) const
{
    for (auto& [_, task] : tasks)
    {
        Cost intrinsicCost = 0;
        for (size_t i = 1; i < task.getNumberOfGoals(); ++i)
        {
            AgentPosition prevPosition = {task.getGoal(i - 1), Orientation::NORTH};
            intrinsicCost += _heuristic.calculateHeuristic(prevPosition, task.getGoal(i));
        }
        task.setIntrinsicCost(intrinsicCost);
    }
}

void Algorithm::finalize(std::vector<Agent>& agents, std::unordered_map<int, Task>& tasks)
{
    _minCost = std::numeric_limits<Cost>::max();
    for (size_t i = 0; i < _optimizers.size(); ++i)
    {
        if (_optimizers[i].getCost() < _minCost)
        {
            _minCost = _optimizers[i].getCost();
            _bestIdx = i;
        }
    }
    for (auto& [_, task] : tasks)
    {
        task.assignAgent(nullptr);
    }
    for (AgentId agentId = 0; agentId < agents.size(); ++agentId)
    {
        int taskId = _optimizers[_bestIdx].getAssignedTaskId(agentId);
        if (taskId == -1)
        {
            agents[agentId].currentTask = nullptr;
        }
        else
        {
            auto it = tasks.find(taskId);
            if (it == tasks.end())
            {
                std::cout << "hey we got a problem " << taskId << std::endl;
            }
            Task* task = &tasks.find(taskId)->second;

            agents[agentId].currentTask = task;
            task->assignAgent(&agents[agentId]);
        }
    }
}
