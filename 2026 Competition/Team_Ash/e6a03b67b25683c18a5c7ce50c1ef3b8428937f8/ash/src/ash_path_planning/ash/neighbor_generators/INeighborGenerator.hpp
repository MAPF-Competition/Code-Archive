#pragma once
#include <memory>

#include "ash/common/AgentPosition.hpp"
#include "ash/common/Types.hpp"

namespace ash {

class INeighborGenerator
{
public:
    virtual bool generateNeighbor(const AgentPosition& agentPosition,
                                  Action action,
                                  AgentPosition& neighbor) const = 0;

    virtual ~INeighborGenerator() = default;
};

using INeighborGeneratorPtr = std::unique_ptr<INeighborGenerator>;

}
