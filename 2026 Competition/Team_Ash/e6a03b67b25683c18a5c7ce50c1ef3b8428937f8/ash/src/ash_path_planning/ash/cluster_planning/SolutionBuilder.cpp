#include "SolutionBuilder.hpp"

#include <algorithm>
#include <numeric>
#include <ostream>

#include "ash/common/AshError.hpp"

namespace ash::cluster_planning {

SolutionBuilder::SolutionBuilder(const DependenceGraph& graph)
    : _graph(graph)
    , _decisions(graph.getNumberOfEdges(), EdgeStatus::UNAVAILABLE)
    , _nextEdge(_graph.getNumberOfEdges(), INVALID_EDGE)
    , _nWaitingAgents(0)
    , _nextAvailableEdge(INVALID_EDGE)
    , _nRemainingZeroCostEdges(0)
    , _costNonSelfEdges(0)
    , _costSelfEdges(0)
{
    _history.reserve(_graph.getNumberOfEdges());
    std::vector<size_t> sortedEdges(_graph.getNumberOfEdges());
    std::iota(sortedEdges.begin(), sortedEdges.end(), 0);
    std::sort(sortedEdges.begin(),
              sortedEdges.end(),
              [this](size_t i, size_t j) { return edgeGoesBefore(i, j); });
    for (size_t i = 1; i < sortedEdges.size(); ++i)
    {
        _nextEdge[sortedEdges[i - 1]] = sortedEdges[i];
    }

    bool firstAvailableEdgeFound = false;
    for (size_t i : sortedEdges)
    {
        const auto& edge = _graph.getEdge(i);

        if (edge.cost == 0)
        {
            ++_nRemainingZeroCostEdges;
        }

        if (!_graph.getNode(edge.to).hasAgent())
        {
            _decisions[i] = EdgeStatus::AVAILABLE;
            if (!firstAvailableEdgeFound)
            {
                _nextAvailableEdge = i;
                firstAvailableEdgeFound = true;
            }
        }
        else if (edge.isSelfEdge())
        {
            _costSelfEdges += edge.cost;
            _decisions[i] = EdgeStatus::SELECTED;
            ++_nWaitingAgents;
        }
    }
    ASH_TERMINATE_UNLESS(_nWaitingAgents == _graph.getNumberOfAgents(),
                         "Not all agent nodes have a self-edge");
}

void SolutionBuilder::selectNext()
{
    auto& frame = _history.emplace_back();

    frame.edge = _nextAvailableEdge;
    frame.decision = EdgeStatus::SELECTED;
    frame.prevNRemainingZeroCostEdges = _nRemainingZeroCostEdges;
    frame.prevCostSelfEdges = _costSelfEdges;
    frame.prevCostNonSelfEdges = _costNonSelfEdges;

    const auto& selectedEdge = _graph.getEdge(_nextAvailableEdge);
    const auto& nodeFrom = _graph.getNode(selectedEdge.from);
    const auto& nodeTo = _graph.getNode(selectedEdge.to);

    _nRemainingZeroCostEdges -= selectedEdge.cost == 0;

    _decisions[_nextAvailableEdge] = EdgeStatus::SELECTED;

    for (size_t i : nodeTo.inEdges)
    {
        if (i != _nextAvailableEdge)
        {
            rejectEdge(i, frame);
        }
    }
    for (size_t i : nodeFrom.outEdges)
    {
        if (i != _nextAvailableEdge)
        {
            rejectEdge(i, frame);
        }
    }

    for (size_t i : nodeFrom.inEdges)
    {
        if (_decisions[i] == EdgeStatus::UNAVAILABLE)
        {
            frame.transitions.push_back({i, EdgeStatus::UNAVAILABLE, EdgeStatus::AVAILABLE});
            _decisions[i] = EdgeStatus::AVAILABLE;
            if (edgeGoesBefore(i, _nextAvailableEdge))
            {
                _nextAvailableEdge = i;
            }
        }
    }

    _costNonSelfEdges += selectedEdge.cost;
    --_nWaitingAgents;
    advance();
}

void SolutionBuilder::rejectNext()
{
    auto& frame = _history.emplace_back();
    frame.edge = _nextAvailableEdge;
    frame.decision = EdgeStatus::REJECTED;
    frame.prevNRemainingZeroCostEdges = _nRemainingZeroCostEdges;
    frame.prevCostSelfEdges = _costSelfEdges;
    frame.prevCostNonSelfEdges = _costNonSelfEdges;
    _nRemainingZeroCostEdges -= _graph.getEdge(_nextAvailableEdge).cost == 0;
    _decisions[_nextAvailableEdge] = EdgeStatus::REJECTED;
    advance();
}

void SolutionBuilder::undo()
{
    const auto& frame = _history.back();
    for (const auto& [i, previousStatus, _] : frame.transitions)
    {
        _decisions[i] = previousStatus;
    }
    _nWaitingAgents += frame.decision == EdgeStatus::SELECTED;
    _decisions[frame.edge] = EdgeStatus::AVAILABLE;
    _nextAvailableEdge = frame.edge;
    _nRemainingZeroCostEdges = frame.prevNRemainingZeroCostEdges;
    _costSelfEdges = frame.prevCostSelfEdges;
    _costNonSelfEdges = frame.prevCostNonSelfEdges;
    _history.pop_back();
}

size_t SolutionBuilder::getNextAvailableEdge() const
{
    return _nextAvailableEdge;
}

bool SolutionBuilder::hasAvailableEdges() const
{
    return _nextAvailableEdge != INVALID_EDGE;
}

Cost SolutionBuilder::getCost() const
{
    return _costNonSelfEdges + _costSelfEdges;
}

Cost SolutionBuilder::getLowerBound() const
{
    return _costNonSelfEdges
         + std::max(0,
                    static_cast<int>(_nWaitingAgents) - static_cast<int>(_nRemainingZeroCostEdges));
}

Solution SolutionBuilder::getSolution() const
{
    Solution solution;
    solution.selectedEdges.reserve(_graph.getNumberOfAgents());
    solution.cost = getCost();
    for (size_t i = 0; solution.selectedEdges.size() < _graph.getNumberOfAgents(); ++i)
    {
        if (_decisions[i] == EdgeStatus::SELECTED)
        {
            solution.selectedEdges.push_back(i);
        }
    }
    return solution;
}

bool SolutionBuilder::edgeGoesBefore(size_t i, size_t j) const
{
    const auto& edgeI = _graph.getEdge(i);
    const auto& edgeJ = _graph.getEdge(j);
    if (edgeI.cost != edgeJ.cost)
    {
        return edgeI.cost < edgeJ.cost;
    }
    return i < j;
}

void SolutionBuilder::advance()
{
    while (_nextAvailableEdge != INVALID_EDGE
           && _decisions[_nextAvailableEdge] != EdgeStatus::AVAILABLE)
    {
        _nextAvailableEdge = _nextEdge[_nextAvailableEdge];
    }
}

void SolutionBuilder::rejectEdge(size_t i, HistoryFrame& frame)
{
    if (_decisions[i] != EdgeStatus::REJECTED)
    {
        const auto& edge = _graph.getEdge(i);
        frame.transitions.push_back({i, _decisions[i], EdgeStatus::REJECTED});
        _decisions[i] = EdgeStatus::REJECTED;
        _nRemainingZeroCostEdges -= _graph.getEdge(i).cost == 0;
        _costSelfEdges -= edge.isSelfEdge() ? edge.cost : 0;
    }
}

std::ostream& operator<<(std::ostream& out, EdgeStatus status)
{
    switch (status)
    {
        case EdgeStatus::UNAVAILABLE:
            return out << "UNAVAILABLE";
        case EdgeStatus::AVAILABLE:
            return out << "AVAILABLE";
        case EdgeStatus::SELECTED:
            return out << "SELECTED";
        case EdgeStatus::REJECTED:
            return out << "REJECTED";
    }
    return out << "UNKNOWN (" << static_cast<int>(status) << ')';
}
}
