#include "TrafficPlanner.hpp"

#include <iostream>

#include "ash/common/Map.hpp"
#include "ash/cost_functions/TrafficCostFunction.hpp"
#include "ash/neighbor_generators/RoadmapSuccessorGenerator.hpp"
#include "ash/thread_pool/ThreadPool.hpp"

using namespace ash::traffic_planner;

TrafficPlanner::TrafficPlanner(const Map& map,
                               const ActionModel& actionModel,
                               const INeighborGenerator& successorGenerator,
                               const IHeuristic& heuristic,
                               size_t nAgents,
                               size_t horizon,
                               size_t nBlocks)
    : _map(map)
    , _actionModel(actionModel)
    , _successorGenerator(successorGenerator)
    , _heuristic(heuristic)
    , _trafficMonitor(map)
    , _costFunction(_trafficMonitor)
    , _cachedPlans(nAgents)
    , _currentPartition(nAgents)
    , _horizon(horizon)
    , _nBlocks(nBlocks)
{
    size_t nThreads = ThreadPool::get().getNumberOfThreads();
    _searchAlgos.reserve(nThreads);
    for (size_t i = 0; i < nThreads; ++i)
    {
        _searchAlgos.emplace_back(_map,
                                  _actionModel,
                                  _costFunction,
                                  _heuristic,
                                  _successorGenerator,
                                  _horizon,
                                  AStar::QueueType::HEAP);
    }
}

void TrafficPlanner::reset()
{
    for (auto& cachedPlan : _cachedPlans)
    {
        cachedPlan.reset();
    }
}

void TrafficPlanner::reset(const std::vector<Agent*>& agents)
{
    for (const auto* agent : agents)
    {
        auto& cachedPlan = _cachedPlans[agent->id];
        bool onTrack = false;
        for (size_t i = 0; i < cachedPlan.lastTrajectory.size() / 2; ++i)
        {
            if (agent->currentPosition.locationIndex == cachedPlan.lastTrajectory[i].locationIndex)
            {
                cachedPlan.currentPositionIndex = i;
                onTrack = true;
                break;
            }
        }
        if (!onTrack)
        {
            cachedPlan.reset();
        }
    }
}

void TrafficPlanner::update(const std::vector<Agent*>& agents)
{
    updateCache(agents);
    initPartition(agents);
    initMonitor();

    size_t nElementsPerBlock = _currentPartition.agentsNotOnTrack.size() / _nBlocks;
    size_t nRemainder = _currentPartition.agentsNotOnTrack.size() % _nBlocks;

    size_t beginBlock = 0;
    for (size_t blockIdx = 0; blockIdx < _nBlocks; ++blockIdx)
    {
        size_t nElementsThisBlock = nElementsPerBlock + (blockIdx < nRemainder);
        size_t endBlock = beginBlock + nElementsThisBlock;
        planBlock(beginBlock, endBlock);
        beginBlock += nElementsThisBlock;
    }
}

std::optional<ash::Action> TrafficPlanner::getPreferredAction(const Agent& agent) const
{
    const auto& cachedPlan = _cachedPlans[agent.id];
    if (!cachedPlan.isOnTrack(agent) || !agent.getNextErrand().has_value())
    {
        return {};
    }
    return cachedPlan.lastPlan[cachedPlan.currentPositionIndex];
}

const ash::TrafficMonitor& TrafficPlanner::getTrafficMonitor() const
{
    return _trafficMonitor;
}

const ash::ICostFunction& TrafficPlanner::getCostFunction() const
{
    return _costFunction;
}

void TrafficPlanner::CachedPlan::reset()
{
    lastTrajectory.clear();
    currentPositionIndex = 0;
    lastPlan.clear();
    goal = Map::NON_TRAVERSABLE_CELL;
}

bool TrafficPlanner::CachedPlan::isOnTrack(const Agent& agent) const
{
    auto errand = agent.getNextErrand();
    if (!errand.has_value())
    {
        return true;
    }
    if (*errand != goal)
    {
        return false;
    }
    if (lastTrajectory.empty() || currentPositionIndex >= lastTrajectory.size())
    {
        return false;
    }
    auto expectedLocation = lastTrajectory[currentPositionIndex].locationIndex;
    auto currentLocation = agent.currentPosition.locationIndex;
    return currentLocation == expectedLocation;
}

void TrafficPlanner::CachedPlan::update(const Agent& agent)
{
    if (agent.getNextErrand() != goal)
    {
        reset();
        return;
    }
    if (currentPositionIndex < lastTrajectory.size()
        && lastTrajectory[currentPositionIndex].locationIndex
               == agent.currentPosition.locationIndex)
    {
        return;
    }
    if (currentPositionIndex < lastTrajectory.size() - 1
        && lastTrajectory[currentPositionIndex + 1].locationIndex
               == agent.currentPosition.locationIndex)
    {
        ++currentPositionIndex;
        return;
    }
    reset();
}

TrafficPlanner::Partition::Partition(size_t nAgents)
{
    agentsNotOnTrack.reserve(nAgents);
    agentsOnTrack.reserve(nAgents);
}

void TrafficPlanner::updateCache(const std::vector<Agent*>& agents)
{
    for (const auto& agent : agents)
    {
        _cachedPlans[agent->id].update(*agent);
    }
}

void TrafficPlanner::initPartition(const std::vector<Agent*>& agents)
{
    _currentPartition.agentsOnTrack.clear();
    _currentPartition.agentsNotOnTrack.clear();
    for (const auto& agent : agents)
    {
        auto& cachedPlan = _cachedPlans[agent->id];
        if (cachedPlan.isOnTrack(*agent))
        {
            _currentPartition.agentsOnTrack.push_back(agent);
        }
        else
        {
            cachedPlan.reset();
            _currentPartition.agentsNotOnTrack.push_back(agent);
        }
    }
    std::cout << "---\n";
    std::cout << _currentPartition.agentsOnTrack.size() << " agent(s) on track\n";
    std::cout << _currentPartition.agentsNotOnTrack.size() << " agent(s) NOT on track" << std::endl;
}

void TrafficPlanner::initMonitor()
{
    _trafficMonitor.reset();
    for (const auto* agent : _currentPartition.agentsOnTrack)
    {
        const auto& trajectory = _cachedPlans[agent->id].lastTrajectory;
        size_t offset = _cachedPlans[agent->id].currentPositionIndex;
        if (trajectory.empty())
        {
            _trafficMonitor.increaseCost(agent->currentPosition.locationIndex);
        }
        else
        {
            _trafficMonitor.increaseCost(trajectory, offset);
        }
    }
    for (const auto* agent : _currentPartition.agentsNotOnTrack)
    {
        _trafficMonitor.increaseCost(agent->currentPosition.locationIndex);
    }
}

void TrafficPlanner::planSingleAgent(const Agent& agent, size_t threadId)
{
    TraversableCellIndex goal = *agent.getNextErrand();
    auto searchResult = _searchAlgos[threadId].search(agent.currentPosition, goal);
    if (searchResult == SearchResult::NOT_FOUND)
    {
        return;
    }
    auto& cachedPlan = _cachedPlans[agent.id];
    cachedPlan.goal = goal;
    cachedPlan.lastTrajectory = _searchAlgos[threadId].getTrajectory();
    cachedPlan.lastPlan = _searchAlgos[threadId].getPlan();
    cachedPlan.currentPositionIndex = 0;
}

void TrafficPlanner::planBlock(size_t begin, size_t end)
{
    auto& pool = ThreadPool::get();

    auto multifuture =
        pool.enqueueLoop(begin,
                         end,
                         [this, &begin](size_t i, size_t threadId)
                         { planSingleAgent(*_currentPartition.agentsNotOnTrack[i], threadId); });
    multifuture.wait();

    for (size_t i = begin; i < end; ++i)
    {
        const auto* agent = _currentPartition.agentsNotOnTrack[i];
        _trafficMonitor.increaseCost(_cachedPlans[agent->id].lastTrajectory, 1);
    }
}
