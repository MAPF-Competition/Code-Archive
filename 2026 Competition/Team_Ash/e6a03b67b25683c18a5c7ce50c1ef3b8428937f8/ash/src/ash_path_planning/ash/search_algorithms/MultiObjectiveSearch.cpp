#include "MultiObjectiveSearch.hpp"

#include <cmath>

#include <ash/common/PrintableCollection.hpp>

using namespace ash;

namespace {
constexpr unsigned N_ITERATIONS_BEFORE_CHECKING_TIME = 200;
}

MultiObjectiveSearch::MultiObjectiveSearch(const Map& map,
                                           const ActionModel& actions,
                                           const INeighborGenerator& neighborGenerator,
                                           const ICostFunction& primaryCost,
                                           const ICostFunction& secondaryCost,
                                           const IHeuristic& heuristic,
                                           Mode mode,
                                           size_t horizon,
                                           double suboptimalityScaleFactor,
                                           HeapSpecifier heapType)
    : _map(map)
    , _availableActions(actions)
    , _neighborGenerator(neighborGenerator)
    , _primarySearchCost(primaryCost)
    , _secondarySearchCost(secondaryCost)
    , _heuristic(heuristic)
    , _mode(mode)
    , _horizon(horizon)
    , _suboptimalityScaleFactor(suboptimalityScaleFactor)
    , _suboptimalityBound(0)
    , _startPosition()
    , _goal(0)
    , _secondarySearchBound(0)
    , _currentRunIndex(0)
    , _nodeTable(_map.getNumberOfValidAgentPositions())
    , _terminalNodeIndex(0)
    , _lastSearchResult()
    , _nExpansions(0)
    , _nGenerated(0)
    , _elapsedSeconds(0)
{
    _primarySearchOpen = createHeap<PositionIndex, Cost, Cost>(heapType);
    _secondarySearchOpen = createHeap<PositionIndex, Cost, Cost, Cost>(heapType);
}

SearchResult MultiObjectiveSearch::search(const AgentPosition& start,
                                          TraversableCellIndex goal,
                                          Deadline deadline)
{
    auto startTime = Clock::now();
    _startPosition = start;
    _goal = goal;
    _elapsedSeconds = 0;

    SearchResult result = primarySearch(deadline);
    if (result != SearchResult::NOT_FOUND)
    {
        result = secondarySearch(deadline);
    }

    _elapsedSeconds = std::chrono::duration<double>(Clock::now() - startTime).count();

    return _lastSearchResult;
}

Cost MultiObjectiveSearch::getPlanCost() const
{
    checkPlanFound();
    return _nodeTable[_terminalNodeIndex].gCost;
}

Plan MultiObjectiveSearch::getPlan() const
{
    Plan plan;
    PositionIndex currentNodeIndex = _terminalNodeIndex;
    while (_nodeTable[currentNodeIndex].parent != INVALID_NODE_INDEX)
    {
        plan.push_back(_nodeTable[currentNodeIndex].actionFromParent);
        currentNodeIndex = _nodeTable[currentNodeIndex].parent;
    }
    std::reverse(plan.begin(), plan.end());
    return plan;
}

AgentPosition MultiObjectiveSearch::getTerminalPosition() const
{
    checkPlanFound();
    return AgentPosition::fromFlatIndex(_terminalNodeIndex);
}

ISearch::Trajectory MultiObjectiveSearch::getTrajectory() const
{
    checkPlanFound();
    Trajectory trajectory;
    PositionIndex currentNodeIndex = _terminalNodeIndex;
    do
    {
        trajectory.push_back(AgentPosition::fromFlatIndex(currentNodeIndex));
        currentNodeIndex = _nodeTable[currentNodeIndex].parent;
    } while (currentNodeIndex != INVALID_NODE_INDEX);
    std::reverse(trajectory.begin(), trajectory.end());
    return trajectory;
}

double MultiObjectiveSearch::getElapsedSeconds() const
{
    return _elapsedSeconds;
}

size_t MultiObjectiveSearch::getNumberOfExpansions() const
{
    return _nExpansions;
}

size_t MultiObjectiveSearch::getNumberOfGeneratedNodes() const
{
    return _nGenerated;
}

SearchResult MultiObjectiveSearch::getLastSearchResult() const
{
    return _lastSearchResult;
}

void MultiObjectiveSearch::printStats(std::ostream& out) const
{
    static constexpr size_t MAX_N_ACTIONS_TO_SHOW = 20;
    out << "----MultiObjectiveSearch----\n"
        << "Elapsed (s): " << _elapsedSeconds << '\n'
        << "#Expansions: " << _nExpansions << '\n'
        << "#Generated nodes: " << _nGenerated << '\n'
        << "Last search result: " << _lastSearchResult;
    if (_lastSearchResult == SearchResult::FOUND)
    {
        out << '\n';
        out << "Plan: " << PrintableCollection(getPlan(), MAX_N_ACTIONS_TO_SHOW) << '\n'
            << "Plan cost: " << getPlanCost() << '\n'
            << "Trajectory: " << PrintableCollection(getTrajectory(), MAX_N_ACTIONS_TO_SHOW)
            << '\n';
    }
}

SearchResult MultiObjectiveSearch::primarySearch(Deadline deadline)
{
    bool finished = !setupPrimarySearch();
    while (!finished && Clock::now() < deadline)
    {
        unsigned nRemainingIterations = N_ITERATIONS_BEFORE_CHECKING_TIME;
        do
        {
            finished = doPrimaryExpansion();
        } while (--nRemainingIterations > 0 && !finished);
    }

    return finalizeSearch();
}

bool MultiObjectiveSearch::setupPrimarySearch()
{
    ++_currentRunIndex;

    _lastSearchResult = SearchResult::NOT_FOUND;
    _terminalNodeIndex = INVALID_NODE_INDEX;

    Cost costHStartPosition = _heuristic.calculateHeuristic(_startPosition, _goal);
    if (costHStartPosition == IHeuristic::UNREACHABLE)
    {
        return false;
    }

    _primarySearchOpen->clear();

    auto& nodeInfo = _nodeTable[_startPosition.toFlatIndex()];
    nodeInfo.runIndex = _currentRunIndex;
    nodeInfo.planLength = 0;
    nodeInfo.gCost = 0;
    nodeInfo.actionFromParent = {};
    nodeInfo.parent = INVALID_NODE_INDEX;
    nodeInfo.expandedPrimary = nodeInfo.expandedSecondary = false;

    _primarySearchOpen->push(_startPosition.toFlatIndex(), costHStartPosition, costHStartPosition);
    return true;
}

bool MultiObjectiveSearch::doPrimaryExpansion()
{
    if (_primarySearchOpen->isEmpty())
    {
        return true;
    }

    auto parentIndex = _primarySearchOpen->pop();
    auto& parentInfo = _nodeTable[parentIndex];

    ++_nExpansions;

    if (parentInfo.expandedPrimary)
    {
        return false;
    }
    parentInfo.expandedPrimary = true;
    AgentPosition parent = AgentPosition::fromFlatIndex(parentIndex);

    if (parent.locationIndex == _goal)
    {
        _terminalNodeIndex = parentIndex;
        Cost windowOptimumF = parentInfo.gCost + _heuristic.calculateHeuristic(parent, _goal);
        _secondarySearchBound = std::ceil(_suboptimalityScaleFactor * windowOptimumF);
        return true;
    }

    for (auto action : _availableActions)
    {
        relaxPrimary(parent, action);
    }

    return false;
}

void MultiObjectiveSearch::relaxPrimary(const AgentPosition& parent, Action action)
{
    PositionIndex parentIndex = parent.toFlatIndex();
    const auto& parentInfo = _nodeTable[parent.toFlatIndex()];
    AgentPosition successor{};
    if (!_neighborGenerator.generateNeighbor(parent, action, successor))
    {
        return;
    }

    ++_nGenerated;

    Cost actionCost = _primarySearchCost.getActionCost(parent, action, successor);
    Cost successorGCost = parentInfo.gCost + actionCost;
    auto& successorInfo = _nodeTable[successor.toFlatIndex()];
    if (successorInfo.runIndex != _currentRunIndex || successorGCost < successorInfo.gCost)
    {
        successorInfo.runIndex = _currentRunIndex;
        successorInfo.planLength = parentInfo.planLength + 1;
        successorInfo.gCost = successorGCost;
        successorInfo.actionFromParent = action;
        successorInfo.parent = parentIndex;
        successorInfo.expandedPrimary = false;

        Cost successorCostH = _heuristic.calculateHeuristic(successor, _goal);
        Cost successorCostF = successorGCost + successorCostH;
        _primarySearchOpen->push(successor.toFlatIndex(), successorCostF, successorCostH);
    }
}
void MultiObjectiveSearch::setSuboptimalityBound(double suboptimalityBound)
{
    _suboptimalityBound = suboptimalityBound;
}

SearchResult MultiObjectiveSearch::secondarySearch(Deadline deadline)
{
    setupSecondarySearch();
    bool finished = false;
    while (!finished && Clock::now() < deadline)
    {
        unsigned nRemainingIterations = N_ITERATIONS_BEFORE_CHECKING_TIME;
        do
        {
            finished = doSecondaryExpansion();
        } while (--nRemainingIterations > 0 && !finished);
    }

    return finalizeSearch();
}

void MultiObjectiveSearch::setupSecondarySearch()
{
    ++_currentRunIndex;

    Cost costHStartPosition = _heuristic.calculateHeuristic(_startPosition, _goal);
    ASH_TERMINATE_UNLESS(costHStartPosition != IHeuristic::UNREACHABLE,
                         "The goal shouldn't be unreachable");

    _secondarySearchOpen->clear();

    auto& nodeInfo = _nodeTable[_startPosition.toFlatIndex()];
    nodeInfo.runIndex = _currentRunIndex;
    nodeInfo.planLength = 0;
    nodeInfo.sumSecondaryCost = nodeInfo.maxSecondaryCost = nodeInfo.gCost = 0;
    nodeInfo.actionFromParent = {};
    nodeInfo.parent = INVALID_NODE_INDEX;
    nodeInfo.expandedPrimary = nodeInfo.expandedSecondary = false;

    _secondarySearchOpen->push(_startPosition.toFlatIndex(), 0, 0, costHStartPosition);
}

bool MultiObjectiveSearch::doSecondaryExpansion()
{
    if (_secondarySearchOpen->isEmpty())
    {
        return true;
    }

    auto parentIndex = _secondarySearchOpen->pop();
    auto& parentInfo = _nodeTable[parentIndex];

    ++_nExpansions;

    if (parentInfo.expandedSecondary)
    {
        return false;
    }
    parentInfo.expandedSecondary = true;

    AgentPosition parent = AgentPosition::fromFlatIndex(parentIndex);

    if (parent.locationIndex == _goal)
    {
        _terminalNodeIndex = parentIndex;
        return true;
    }

    for (auto action : _availableActions)
    {
        AgentPosition successor{};
        if (!_neighborGenerator.generateNeighbor(parent, action, successor))
        {
            continue;
        }
        ++_nGenerated;

        Cost actionCost = _primarySearchCost.getActionCost(parent, action, successor);
        Cost successorFCost =
            parentInfo.gCost + actionCost + _heuristic.calculateHeuristic(successor, _goal);
        if (successorFCost >= _secondarySearchBound)
        {
            continue;
        }
        relaxSecondary(parent, action);
    }

    return false;
}

std::tuple<Cost, Cost> MultiObjectiveSearch::getSecondaryScore(Cost sumSecondary,
                                                               Cost maxSecondary) const
{
    switch (_mode)
    {
        case Mode::WIDTH_THEN_SUM:
            return std::make_tuple(maxSecondary, sumSecondary);
            break;
        case Mode::SUM_THEN_WIDTH:
            return std::make_tuple(sumSecondary, maxSecondary);
            break;
    }
    ASH_TERMINATE_UNLESS(false, "Non valid mode");
}

void MultiObjectiveSearch::relaxSecondary(const AgentPosition& parent, Action action)
{
    PositionIndex parentIndex = parent.toFlatIndex();
    const auto& parentInfo = _nodeTable[parent.toFlatIndex()];

    AgentPosition successor{};
    if (!_neighborGenerator.generateNeighbor(parent, action, successor))
    {
        return;
    }

    Cost actionCost = _primarySearchCost.getActionCost(parent, action, successor);
    Cost successorHCost = _heuristic.calculateHeuristic(successor, _goal);
    Cost successorFCost = parentInfo.gCost + actionCost + successorHCost;
    // if (successorFCost >= _secondarySearchBound)
    // {
    //     return;
    // }

    Cost secondaryCost = _secondarySearchCost.getActionCost(parent, action, successor);
    auto& successorInfo = _nodeTable[successor.toFlatIndex()];

    Cost tentativeSumCost = parentInfo.sumSecondaryCost + secondaryCost;
    Cost tentativeMaxCost = std::max(parentInfo.maxSecondaryCost, secondaryCost);

    auto tentativeScore = getSecondaryScore(tentativeSumCost, tentativeMaxCost);
    auto currentScore =
        getSecondaryScore(successorInfo.sumSecondaryCost, successorInfo.maxSecondaryCost);
    if (successorInfo.runIndex != _currentRunIndex || tentativeScore < currentScore)
    {
        successorInfo.runIndex = _currentRunIndex;
        successorInfo.planLength = parentInfo.planLength + 1;
        successorInfo.sumSecondaryCost = tentativeSumCost;
        successorInfo.maxSecondaryCost = tentativeSumCost;
        successorInfo.gCost = parentInfo.gCost + actionCost;
        successorInfo.actionFromParent = action;
        successorInfo.parent = parent.toFlatIndex();
        successorInfo.expandedSecondary = false;

        _secondarySearchOpen->push(successor.toFlatIndex(),
                                   std::get<0>(tentativeScore),
                                   std::get<1>(tentativeScore),
                                   successorHCost);
    }
}

SearchResult MultiObjectiveSearch::finalizeSearch()
{
    if (_terminalNodeIndex == INVALID_NODE_INDEX)
    {
        _lastSearchResult = _secondarySearchOpen->isEmpty() && _primarySearchOpen->isEmpty()
                              ? SearchResult::NOT_FOUND
                              : SearchResult::TIMEOUT;
    }
    else
    {
        _lastSearchResult = SearchResult::FOUND;
    }
    return _lastSearchResult;
}

void MultiObjectiveSearch::checkPlanFound() const
{
    ASH_TERMINATE_UNLESS(
        _lastSearchResult == SearchResult::FOUND && _terminalNodeIndex != INVALID_NODE_INDEX,
        "Last search result: " << _lastSearchResult);
}
