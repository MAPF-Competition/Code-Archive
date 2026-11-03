#pragma once
#include "ash/common/AgentPosition.hpp"

namespace ash {

class ISearchObserver
{
public:
    virtual void notifyExpansion(const AgentPosition& expanded) = 0;
    virtual void notifyGeneration(const AgentPosition& generated) = 0;
    virtual ~ISearchObserver() = default;
};

}
