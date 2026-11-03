#pragma once

#include "ash/traffic/TrafficMonitor.hpp"
#include "DefaultCostFunction.hpp"
#include "ICostFunction.hpp"

namespace ash {

class TrafficCostFunction : public ICostFunction
{
public:
    TrafficCostFunction(const TrafficMonitor& trafficMonitor);
    Cost getActionCost(const AgentPosition& src,
                       Action action,
                       const AgentPosition& dst) const override;

private:
    const TrafficMonitor& _trafficMonitor;
    DefaultCostFunction _defaultCostFunction;
};

}
