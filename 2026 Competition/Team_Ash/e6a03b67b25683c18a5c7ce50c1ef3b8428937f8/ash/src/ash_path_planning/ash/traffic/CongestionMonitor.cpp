#include "CongestionMonitor.hpp"

#include <queue>

#include "ash/common/AshError.hpp"

namespace ash {

constexpr unsigned INF = ~0;

CongestionMonitor::CongestionMonitor(const Map& map, unsigned agentNeighborhood)
    : _map(map)
    , _nodes(map.getNumberOfTraversableCells(), {INF, INF})
    , _runnerMap(map.getNumberOfTraversableCells(), INVALID_AGENT_ID)
    , _congestionMap(map.getNumberOfTraversableCells())
    , _agentNeighborhood(agentNeighborhood)
{}

AgentId CongestionMonitor::getRunnerAt(TraversableCellIndex cell) const
{
    return _runnerMap[cell];
}

void CongestionMonitor::addAgent(TraversableCellIndex cell, AgentId agentId)
{
    ASH_TERMINATE_UNLESS(_runnerMap[cell] == INVALID_AGENT_ID,
                         "There's already a runner at " << _map.unravel(cell));
    _runnerMap[cell] = agentId;
    std::queue<TraversableCellIndex> open;
    open.push(cell);
    _nodes[cell] = {_runIndex, 0};
    while (!open.empty())
    {
        auto front = open.front();
        open.pop();
        _congestionMap[front] += 5;
        Cost distanceFront = _nodes[front].distance;
        if (distanceFront >= _agentNeighborhood)
        {
            continue;
        }
        for (auto orientation : ALL_ORIENTATIONS)
        {
            if (auto next = _map.getForwardLocation(front, orientation);
                next != Map::NON_TRAVERSABLE_CELL && _nodes[next].runIndex != _runIndex)
            {
                _nodes[next] = {_runIndex, distanceFront + 1};
                open.push(next);
            }
        }
    }
    ++_runIndex;
}

void CongestionMonitor::aggregate(const CongestionMonitor& other)
{
    ASH_TERMINATE_UNLESS(_congestionMap.size() == other._congestionMap.size(),
                         "Maps of different size");
    for (size_t i = 0; i < _congestionMap.size(); ++i)
    {
        if (other._runnerMap[i] != INVALID_AGENT_ID)

        {
            ASH_TERMINATE_UNLESS(_runnerMap[i] == INVALID_AGENT_ID,
                                 "There's already a runner at " << _map.unravel(i));
            _runnerMap[i] = other._runnerMap[i];
        }
        _congestionMap[i] += other._congestionMap[i];
    }
}

unsigned CongestionMonitor::operator[](TraversableCellIndex cell) const
{
    return _congestionMap[cell];
}

void CongestionMonitor::reset()
{
    std::fill(_runnerMap.begin(), _runnerMap.end(), INVALID_AGENT_ID);
    std::fill(_congestionMap.begin(), _congestionMap.end(), 0);
}

unsigned CongestionMonitor::getMaxCongestion() const
{
    return 2 * _agentNeighborhood * (_agentNeighborhood + 1) + 1;
}
}
