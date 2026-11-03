#pragma once

#include <list>
#include <unordered_map>

namespace DPFork::ADG {

using LocationOrders = std::unordered_map<int, std::list<int>>;

inline bool location_dependency_is_ready(const LocationOrders& orders,
                                         int location, int agent_id)
{
    const auto it = orders.find(location);
    return it == orders.end() || it->second.empty() ||
           it->second.front() == agent_id;
}

inline bool can_go_for_front_action(bool has_front_action,
                                    bool front_action_is_forward,
                                    const LocationOrders& orders,
                                    int target_location,
                                    int agent_id)
{
    if (!has_front_action) return false;
    if (!front_action_is_forward) return true;
    return location_dependency_is_ready(orders, target_location, agent_id);
}

}  // namespace DPFork::ADG
