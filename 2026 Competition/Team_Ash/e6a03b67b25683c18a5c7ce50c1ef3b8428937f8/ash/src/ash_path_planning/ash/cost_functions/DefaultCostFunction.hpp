#pragma once
#include <ash/common/AgentPosition.hpp>

#include "ICostFunction.hpp"

namespace ash {
class DefaultCostFunction : public ICostFunction
{
public:
    Cost getActionCost(const AgentPosition& src,
                       Action action,
                       const AgentPosition& dst) const override;
};
}
