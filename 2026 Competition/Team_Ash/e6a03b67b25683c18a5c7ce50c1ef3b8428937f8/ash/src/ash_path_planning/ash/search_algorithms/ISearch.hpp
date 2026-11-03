

#pragma once
#include <chrono>
#include <memory>
#include <ostream>

#include <ash/common/AgentPosition.hpp>

#include "ISearchObserver.hpp"

namespace ash {

class ISearch
{
public:
    using Trajectory = std::vector<AgentPosition>;

    virtual SearchResult search(const AgentPosition& startPosition,
                                TraversableCellIndex goal,
                                Deadline deadline = INFINITE_DEADLINE) = 0;
    virtual Cost getPlanCost() const = 0;
    virtual Plan getPlan() const = 0;
    virtual AgentPosition getTerminalPosition() const = 0;
    virtual Trajectory getTrajectory() const = 0;
    virtual double getElapsedSeconds() const = 0;
    virtual size_t getNumberOfExpansions() const = 0;
    virtual size_t getNumberOfGeneratedNodes() const = 0;
    virtual SearchResult getLastSearchResult() const = 0;
    virtual void printStats(std::ostream& out) const = 0;
    virtual void addObserver(ISearchObserver& observer) = 0;
    virtual ~ISearch() = default;
};

using ISearchPtr = std::unique_ptr<ISearch>;
} // ash
