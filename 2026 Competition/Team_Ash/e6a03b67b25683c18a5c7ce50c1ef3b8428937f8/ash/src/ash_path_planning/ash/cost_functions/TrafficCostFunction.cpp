#include "TrafficCostFunction.hpp"

namespace ash {

TrafficCostFunction::TrafficCostFunction(const TrafficMonitor& trafficMonitor)
    : _trafficMonitor(trafficMonitor)
{}

Cost TrafficCostFunction::getActionCost(const AgentPosition& src,
                                        Action action,
                                        const AgentPosition& dst) const
{
    // Cost cost = _defaultCostFunction.getActionCost(src, action, dst);
    // Cost trafficSrc = _trafficMonitor.getCost(src.locationIndex);
    // Cost trafficDst = _trafficMonitor.getCost(dst.locationIndex);
    // Cost inc = trafficDst > trafficSrc ? trafficDst - trafficSrc : 0;
    // inc += trafficDst >= 1 && trafficDst >= trafficSrc;
    // return cost + inc;
    return _defaultCostFunction.getActionCost(src, action, dst)
         + (_trafficMonitor.getCost(dst.locationIndex) + 3) / 4;
}

}
