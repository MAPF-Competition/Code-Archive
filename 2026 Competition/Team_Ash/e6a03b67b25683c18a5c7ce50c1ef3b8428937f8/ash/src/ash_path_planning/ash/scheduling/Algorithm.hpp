

#pragma once
#include <random>
#include <unordered_map>

#include <ash/common/Task.hpp>
#include <ash/heuristics/IHeuristic.hpp>

#include "Optimizer.hpp"

namespace ash::scheduling {

class Algorithm
{
public:
    Algorithm(const IHeuristic& heuristic, size_t seed = 0);
    void schedule(std::vector<Agent>& agents,
                  std::unordered_map<int, Task>& tasks,
                  Deadline deadline = Deadline::max());
    void schedule(std::vector<Agent>& agents, std::unordered_map<int, Task>& tasks, int timeoutMs);
    Cost getCost() const;
    int getAssignedTaskId(AgentId agentId) const;
    double getElapsedSeconds() const;
    const std::vector<int>& getBestAssignment() const;

private:
    void setIntrinsicCosts(std::unordered_map<int, Task>& tasks) const;
    void finalize(std::vector<Agent>& agents, std::unordered_map<int, Task>& tasks);

    const IHeuristic& _heuristic;
    std::vector<Optimizer> _optimizers;
    size_t _bestIdx;
    Cost _minCost;
    double _elapsedSeconds;
};

} // scheduling
