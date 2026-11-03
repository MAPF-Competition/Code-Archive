#include "SearchBase.hpp"

#include <algorithm>

#include "ash/common/AshError.hpp"
#include "ash/common/PrintableCollection.hpp"

namespace {

struct ExpandedAgentPosition
{
    ash::Coordinate row;
    ash::Coordinate col;
    ash::Orientation orientation;
};

std::ostream& operator<<(std::ostream& os, const ExpandedAgentPosition& pos)
{
    return os << '{' << pos.row << ", " << pos.col << ", " << pos.orientation << '}';
}

std::vector<ExpandedAgentPosition> expandTrajectory(const ash::Map& map,
                                                    const ash::ISearch::Trajectory& trajectory)
{
    std::vector<ExpandedAgentPosition> result;
    result.reserve(trajectory.size());
    for (const auto& position : trajectory)
    {
        auto [row, col] = map.unravel(position.locationIndex);
        result.push_back({row, col, position.orientation});
    }

    return result;
}

}

namespace ash {

SearchBase::SearchBase(const Map& map, std::string algorithmName)
    : _map(map)
    , _nodeTable(map.getNumberOfValidAgentPositions())
    , _algorithmName(std::move(algorithmName))
{}

SearchResult SearchBase::search(const AgentPosition& startPosition,
                                TraversableCellIndex goal,
                                Deadline deadline)
{
    static constexpr unsigned N_ITERATIONS_BEFORE_CHECKING_TIME = 200;

    auto start = Clock::now();
    _runIndex++;
    _nExpansions = _nGenerated = 0;
    _elapsedSeconds = 0;
    _startPosition = startPosition;
    _goal = goal;
    _lastSearchResult = SearchResult::NOT_FOUND;
    _terminalNodeIndex = INVALID_NODE_INDEX;
    bool finished = !setup();
    while (!finished && Clock::now() < deadline)
    {
        unsigned nRemainingIterations = N_ITERATIONS_BEFORE_CHECKING_TIME;
        do
        {
            finished = doStep();
        } while (--nRemainingIterations > 0 && !finished);
    }
    if (_terminalNodeIndex != INVALID_NODE_INDEX)
    {
        _lastSearchResult = SearchResult::FOUND;
    }
    else
    {
        _lastSearchResult = finished ? SearchResult::NOT_FOUND : SearchResult::TIMEOUT;
    }
    auto elapsed = Clock::now() - start;
    _elapsedSeconds = std::chrono::duration<double>(elapsed).count();
    finalize();
    return _lastSearchResult;
}

Cost SearchBase::getPlanCost() const
{
    checkPlanFound();
    return _nodeTable[_terminalNodeIndex].costG;
}

Plan SearchBase::getPlan() const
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

AgentPosition SearchBase::getTerminalPosition() const
{
    checkPlanFound();
    return AgentPosition::fromFlatIndex(_terminalNodeIndex);
}

ISearch::Trajectory SearchBase::getTrajectory() const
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

double SearchBase::getElapsedSeconds() const
{
    return _elapsedSeconds;
}

size_t SearchBase::getNumberOfExpansions() const
{
    return _nExpansions;
}

size_t SearchBase::getNumberOfGeneratedNodes() const
{
    return _nGenerated;
}

SearchResult SearchBase::getLastSearchResult() const
{
    return _lastSearchResult;
}

void SearchBase::printStats(std::ostream& out) const
{
    static constexpr size_t MAX_N_ACTIONS_TO_SHOW = 20;
    out << "----" << _algorithmName << "----\n"
        << "Elapsed (s): " << _elapsedSeconds << '\n'
        << "#Expansions: " << _nExpansions << '\n'
        << "#Generated nodes: " << _nGenerated << '\n'
        << "Last search result: " << _lastSearchResult;
    if (_lastSearchResult == SearchResult::FOUND)
    {
        auto trajectory = expandTrajectory(_map, getTrajectory());
        out << '\n';
        out << "Plan: " << PrintableCollection(getPlan(), MAX_N_ACTIONS_TO_SHOW) << '\n'
            << "Plan cost: " << getPlanCost() << '\n'
            << "Trajectory: " << PrintableCollection(trajectory, MAX_N_ACTIONS_TO_SHOW + 1) << '\n';
    }
}

void SearchBase::addObserver(ISearchObserver& observer)
{
#if ENABLE_INSTRUMENTALIZATION
    _observers.push_back(&observer);
#endif
}

#if ENABLE_INSTRUMENTALIZATION
void SearchBase::notifyExpansion(const AgentPosition& agentPosition) const
{
    for (auto* observer : _observers)
    {
        observer->notifyExpansion(agentPosition);
    }
}

void SearchBase::notifyGeneration(const AgentPosition& agentPosition) const
{
    for (auto* observer : _observers)
    {
        observer->notifyGeneration(agentPosition);
    }
}
#endif

void SearchBase::checkPlanFound() const
{
    ASH_TERMINATE_UNLESS(
        _lastSearchResult == SearchResult::FOUND && _terminalNodeIndex != INVALID_NODE_INDEX,
        "Last search result: " << _lastSearchResult);
}

}
