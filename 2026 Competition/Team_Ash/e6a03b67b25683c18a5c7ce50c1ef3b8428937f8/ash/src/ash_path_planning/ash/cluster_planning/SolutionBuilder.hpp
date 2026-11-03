#pragma once
#include <vector>

#include "DependenceGraph.hpp"

namespace ash::cluster_planning {

enum class EdgeStatus
{
    UNAVAILABLE,
    AVAILABLE,
    SELECTED,
    REJECTED
};

struct Solution
{
    std::vector<size_t> selectedEdges;
    Cost cost;
};

class SolutionBuilder
{
public:
    static constexpr size_t INVALID_EDGE = ~0ULL;

    SolutionBuilder(const DependenceGraph& graph);
    void selectNext();
    void rejectNext();
    void undo();
    size_t getNextAvailableEdge() const;
    bool hasAvailableEdges() const;
    Cost getCost() const;
    Cost getLowerBound() const;
    Solution getSolution() const;

private:
    struct Transition
    {
        size_t edge;
        EdgeStatus previousStatus;
        EdgeStatus newStatus;
    };

    struct HistoryFrame
    {
        std::vector<Transition> transitions;
        size_t edge;
        size_t prevNRemainingZeroCostEdges;
        Cost prevCostNonSelfEdges;
        Cost prevCostSelfEdges;
        EdgeStatus decision;
    };

    bool edgeGoesBefore(size_t i, size_t j) const;
    void advance();
    void rejectEdge(size_t i, HistoryFrame& frame);

    const DependenceGraph& _graph;
    std::vector<EdgeStatus> _decisions;
    std::vector<size_t> _nextEdge;
    std::vector<HistoryFrame> _history;
    size_t _nWaitingAgents;
    size_t _nextAvailableEdge;
    size_t _nRemainingZeroCostEdges;
    Cost _costNonSelfEdges;
    Cost _costSelfEdges;
};

std::ostream& operator<<(std::ostream& out, EdgeStatus status);

}
