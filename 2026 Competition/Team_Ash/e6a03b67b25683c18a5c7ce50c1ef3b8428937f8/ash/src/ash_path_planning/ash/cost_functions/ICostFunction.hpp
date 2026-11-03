#pragma once
#include <memory>

#include "ash/common/AgentPosition.hpp"
#include "ash/common/Types.hpp"

namespace ash {

class ICostFunction
{
public:
    virtual Cost getActionCost(const AgentPosition& src,
                               Action action,
                               const AgentPosition& dst) const = 0;
    virtual ~ICostFunction() = default;
};

using ICostFunctionPtr = std::unique_ptr<ICostFunction>;

}
