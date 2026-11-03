#include "TrafficMonitor.hpp"

#include <queue>

#include "ash/common/AshError.hpp"

namespace ash {

constexpr unsigned INF = ~0;

TrafficMonitor::TrafficMonitor(const Map& map)
    : _traffic(map.getNumberOfTraversableCells())
    , _maxTraffic(0)
{}

void TrafficMonitor::reset()
{
    std::fill(_traffic.begin(), _traffic.end(), 0);
    _maxTraffic = 0;
}

void TrafficMonitor::decreaseCost(TraversableCellIndex cell)
{
    if (_traffic[cell])
    {
        --_traffic[cell];
    }
}

void TrafficMonitor::increaseCost(TraversableCellIndex cell)
{
    _maxTraffic = std::max(_maxTraffic, ++_traffic[cell]);
}

void TrafficMonitor::increaseCost(const std::vector<AgentPosition>& trajectory, size_t offset)
{
    for (size_t i = offset; i < trajectory.size(); ++i)
    {
        _maxTraffic = std::max(_maxTraffic, ++_traffic[trajectory[i].locationIndex]);
    }
}

Cost TrafficMonitor::getCost(TraversableCellIndex cell) const
{
    return _traffic[cell];
}

Cost TrafficMonitor::getMaxTraffic() const
{
    return _maxTraffic;
}
}
