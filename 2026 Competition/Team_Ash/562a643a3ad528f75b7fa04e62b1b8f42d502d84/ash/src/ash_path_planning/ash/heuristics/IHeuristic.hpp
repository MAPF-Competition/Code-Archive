#pragma once
#include <limits>
#include <memory>
#include <ostream>

#include "ash/common/AgentPosition.hpp"
#include "ash/common/Types.hpp"

namespace ash {

class IHeuristic
{
public:
    static constexpr Cost UNREACHABLE = std::numeric_limits<unsigned short>::max();
    virtual Cost calculateHeuristic(const AgentPosition& agentPosition,
                                    TraversableCellIndex goal) const = 0;
    virtual void printStats(std::ostream& out) const = 0;
    virtual size_t getMemoryUsage() const = 0;
    virtual double getInitializationTimeSeconds() const = 0;
    virtual ~IHeuristic() = default;
};

using IHeuristicPtr = std::unique_ptr<IHeuristic>;

}
