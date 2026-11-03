#include "Optimizer.hpp"

#include <numeric>

#include "ash/common/PrintableCollection.hpp"

namespace {

bool edgeGoesBefore(const ash::cluster_planning::DependenceGraph& graph, size_t i, size_t j)
{
    const auto& edgeI = graph.getEdge(i);
    const auto& edgeJ = graph.getEdge(j);
    if (edgeI.cost != edgeJ.cost)
    {
        return edgeI.cost < edgeJ.cost;
    }
    return i < j;
}

}

namespace ash::cluster_planning {

Optimizer::Optimizer(const DependenceGraph& graph)
    : _graph(graph)
    , _solutionBuilder(_graph)
    , _bestSolution(_solutionBuilder.getSolution())
{}

void Optimizer::optimize(Deadline deadline)
{
    auto start = Clock::now();

    if (!stackNextAvailableEdge())
    {
        checkSolution();
    }
    while (!_stack.empty() && Clock::now() < deadline)
    {
        auto [edge, previousDecision] = _stack.back();
        _stack.pop_back();
        EdgeStatus nextDecision = EdgeStatus::AVAILABLE;
        switch (previousDecision)
        {
            case EdgeStatus::AVAILABLE:
                _solutionBuilder.selectNext();
                nextDecision = EdgeStatus::SELECTED;
                break;
            case EdgeStatus::SELECTED:
                _solutionBuilder.undo();
                _solutionBuilder.rejectNext();
                nextDecision = EdgeStatus::REJECTED;
                break;
            case EdgeStatus::REJECTED:
                _solutionBuilder.undo();
                break;
        }

        if (nextDecision != EdgeStatus::AVAILABLE)
        {
            _stack.push_back({edge, nextDecision});
            if (_solutionBuilder.getLowerBound() < _bestSolution.cost && !stackNextAvailableEdge())
            {
                checkSolution();
            }
        }
    }

    _elapsed = std::chrono::duration<double>(Clock::now() - start).count();
}

void Optimizer::printStats(std::ostream& out) const
{
    std::vector<DependenceGraph::Edge> selectedEdges;
    selectedEdges.reserve(_bestSolution.selectedEdges.size());
    for (size_t i : _bestSolution.selectedEdges)
    {
        selectedEdges.push_back(_graph.getEdge(i));
    }
    out << "Elapsed (s): " << _elapsed << '\n';
    out << "Selected edges: " << PrintableCollection(selectedEdges, 10) << '\n';
    out << "Cost: " << _bestSolution.cost << '\n';
    out << "Number of solutions checked: " << _nSolutionsChecked << '\n';
}

const Solution& Optimizer::getBestSolution()
{
    return _bestSolution;
}

size_t Optimizer::getNumberOfSolutionsChecked() const
{
    return _nSolutionsChecked;
}

bool Optimizer::stackNextAvailableEdge()
{
    if (size_t nextEdge = _solutionBuilder.getNextAvailableEdge();
        nextEdge != SolutionBuilder::INVALID_EDGE)
    {
        _stack.push_back({nextEdge, EdgeStatus::AVAILABLE});
        return true;
    }
    return false;
}

void Optimizer::checkSolution()
{
    if (_solutionBuilder.getCost() < _bestSolution.cost)
    {
        _bestSolution = _solutionBuilder.getSolution();
    }
    ++_nSolutionsChecked;
}

GreedyOptimizer::GreedyOptimizer(const DependenceGraph& graph) : _graph(graph) {}

void GreedyOptimizer::optimize()
{
    auto start = Clock::now();
    SolutionBuilder solutionBuilder(_graph);
    while (solutionBuilder.hasAvailableEdges())
    {
        solutionBuilder.selectNext();
    }
    _solution = solutionBuilder.getSolution();
    _elapsed = std::chrono::duration<double>(Clock::now() - start).count();
}

void GreedyOptimizer::printStats(std::ostream& out) const
{
    std::vector<DependenceGraph::Edge> selectedEdges;
    selectedEdges.reserve(_solution.selectedEdges.size());
    for (size_t i : _solution.selectedEdges)
    {
        selectedEdges.push_back(_graph.getEdge(i));
    }
    out << "Elapsed (s): " << _elapsed << '\n';
    out << "Selected edges: " << PrintableCollection(selectedEdges, 10) << '\n';
    out << "Cost: " << _solution.cost << '\n';
}

const Solution& GreedyOptimizer::getBestSolution() const
{
    return _solution;
}

}
