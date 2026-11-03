#include "CongestionCostFunction.hpp"

namespace ash {

CongestionCostFunction::CongestionCostFunction(const CongestionMonitor& trafficMonitor)
    : _trafficMonitor(trafficMonitor)
{}

Cost CongestionCostFunction::getActionCost(const AgentPosition& src,
                                           Action action,
                                           const AgentPosition& dst) const
{
    return _defaultCostFunction.getActionCost(src, action, dst)
         + _trafficMonitor[dst.locationIndex];
}
}
