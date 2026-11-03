#pragma once
#include "DependenceGraph.hpp"
#include "SolutionBuilder.hpp"

namespace ash::cluster_planning {

class Optimizer
{
public:
    Optimizer(const DependenceGraph& graph);
    void optimize(Deadline deadline = Deadline::max());
    void printStats(std::ostream& out) const;
    const Solution& getBestSolution();
    size_t getNumberOfSolutionsChecked() const;

private:
    using Clock = std::chrono::steady_clock;
    using TimePoint = Clock::time_point;

    struct Decision
    {
        size_t edge;
        EdgeStatus decision;
    };

    bool stackNextAvailableEdge();
    void checkSolution();

    const DependenceGraph& _graph;
    SolutionBuilder _solutionBuilder;
    Solution _bestSolution;
    std::vector<Decision> _stack;
    size_t _nSolutionsChecked = 0;
    double _elapsed = 0;
};

class GreedyOptimizer
{
public:
    GreedyOptimizer(const DependenceGraph& graph);
    void optimize();
    void printStats(std::ostream& out) const;
    const Solution& getBestSolution() const;

private:
    const DependenceGraph& _graph;
    Solution _solution;
    double _elapsed = 0;
};

}
