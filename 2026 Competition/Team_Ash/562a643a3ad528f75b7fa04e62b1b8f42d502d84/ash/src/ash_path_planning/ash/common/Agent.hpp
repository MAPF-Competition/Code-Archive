#pragma once
#include <optional>

#include <ash/common/AgentPosition.hpp>
#include <ash/common/Task.hpp>
#include <ash/common/Types.hpp>

namespace ash {

struct Agent
{
    AgentId id = 0;
    Priority priority = 0;
    AgentPosition initialPosition{};
    AgentPosition currentPosition{};
    Task* currentTask = nullptr;
    Plan currentPlan;

    [[maybe_unused]] bool tryUpdateErrand() const;
    std::optional<TraversableCellIndex> getNextErrand() const;
};

} // ash
