#pragma once

#include "ash/traffic/CongestionMonitor.hpp"
#include "DefaultCostFunction.hpp"
#include "ICostFunction.hpp"

namespace ash {

class CongestionCostFunction : public ICostFunction
{
public:
    CongestionCostFunction(const CongestionMonitor& trafficMonitor);
    Cost getActionCost(const AgentPosition& src,
                       Action action,
                       const AgentPosition& dst) const override;

private:
    const CongestionMonitor& _trafficMonitor;
    DefaultCostFunction _defaultCostFunction;
};

}
