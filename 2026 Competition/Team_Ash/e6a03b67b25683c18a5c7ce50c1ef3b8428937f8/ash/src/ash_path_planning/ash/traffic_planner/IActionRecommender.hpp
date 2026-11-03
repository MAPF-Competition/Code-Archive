

#pragma once
#include <memory>
#include <optional>

#include <ash/common/Types.hpp>

namespace ash::traffic_planner {

class IActionRecommender
{
public:
    using MaybeAction = std::optional<Action>;
    virtual MaybeAction getPreferredAction(const Agent& agent) const = 0;
    virtual ~IActionRecommender() = default;
};

using IActionRecommenderPtr = std::unique_ptr<IActionRecommender>;

}
