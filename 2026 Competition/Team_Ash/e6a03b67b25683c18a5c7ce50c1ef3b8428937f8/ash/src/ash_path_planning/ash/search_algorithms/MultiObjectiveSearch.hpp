#pragma once

#include <ash/cost_functions/ICostFunction.hpp>
#include <ash/data_structures/Heap.hpp>
#include <ash/data_structures/IHeap.hpp>
#include <ash/heuristics/IHeuristic.hpp>
#include <ash/neighbor_generators/INeighborGenerator.hpp>

#include "ash/common/ActionModel.hpp"
#include "ash/common/AgentPosition.hpp"
#include "ash/common/Map.hpp"
#include "ISearch.hpp"

namespace ash {

class MultiObjectiveSearch : public ISearch
{
public:
    enum class Mode
    {
        WIDTH_THEN_SUM,
        SUM_THEN_WIDTH
    };

    MultiObjectiveSearch(const Map& map,
                         const ActionModel& actions,
                         const INeighborGenerator& neighborGenerator,
                         const ICostFunction& primaryCost,
                         const ICostFunction& secondaryCost,
                         const IHeuristic& heuristic,
                         Mode mode = Mode::WIDTH_THEN_SUM,
                         size_t horizon = ~0ULL,
                         double suboptimalityScaleFactor = 0.99,
                         HeapSpecifier heapType = HeapSpecifier::STD);

    SearchResult search(const AgentPosition& start,
                        TraversableCellIndex goal,
                        Deadline deadline = Deadline::max()) override;
    Cost getPlanCost() const override;
    Plan getPlan() const override;
    AgentPosition getTerminalPosition() const override;
    Trajectory getTrajectory() const override;
    double getElapsedSeconds() const override;
    size_t getNumberOfExpansions() const override;
    size_t getNumberOfGeneratedNodes() const override;
    SearchResult getLastSearchResult() const override;
    void printStats(std::ostream& out) const override;
    void addObserver(ISearchObserver& observer) override {}
    void setSuboptimalityBound(double suboptimalityBound);

private:
    static constexpr PositionIndex INVALID_NODE_INDEX = ~0U;

    struct NodeInfo
    {
        size_t runIndex = 0;
        size_t planLength = 0;
        Cost sumSecondaryCost = 0;
        Cost maxSecondaryCost = 0;
        Cost gCost = 0;
        Action actionFromParent = {};
        PositionIndex parent = INVALID_NODE_INDEX;
        bool expandedPrimary = false;
        bool expandedSecondary = false;
    };

    SearchResult primarySearch(Deadline deadline);
    bool setupPrimarySearch();
    bool doPrimaryExpansion();
    void relaxPrimary(const AgentPosition& parent, Action action);

    SearchResult secondarySearch(Deadline deadline);
    void setupSecondarySearch();
    bool doSecondaryExpansion();
    std::tuple<Cost, Cost> getSecondaryScore(Cost sumSecondary, Cost maxSecondary) const;
    void relaxSecondary(const AgentPosition& parent, Action action);

    SearchResult finalizeSearch();
    void checkPlanFound() const;

private:
    const Map& _map;
    const ActionModel& _availableActions;
    const INeighborGenerator& _neighborGenerator;
    const ICostFunction& _primarySearchCost;
    const ICostFunction& _secondarySearchCost;
    const IHeuristic& _heuristic;
    Mode _mode;
    size_t _horizon;
    double _suboptimalityScaleFactor;
    double _suboptimalityBound;

    AgentPosition _startPosition;
    TraversableCellIndex _goal;
    Cost _secondarySearchBound;

    size_t _currentRunIndex;
    std::vector<NodeInfo> _nodeTable;
    IHeapPtr<PositionIndex, Cost, Cost> _primarySearchOpen;
    IHeapPtr<PositionIndex, Cost, Cost, Cost> _secondarySearchOpen;

    PositionIndex _terminalNodeIndex;
    SearchResult _lastSearchResult;

    size_t _nExpansions;
    size_t _nGenerated;
    double _elapsedSeconds;
};

}
