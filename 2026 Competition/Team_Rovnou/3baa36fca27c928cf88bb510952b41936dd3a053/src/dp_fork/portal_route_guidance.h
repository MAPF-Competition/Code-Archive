#pragma once

// Persistent and rollout-local operations over immutable portal route
// families.  Route construction and door-capacity scoring stay in
// portal_route_family.h; this file owns selection deltas, lease rebasing, and
// step-by-step waypoint guidance.

#include <algorithm>
#include <cstdint>
#include <optional>
#include <vector>

#include "portal_route_family.h"

namespace DPFork::PortalRoutes {

inline std::vector<int> select_routes(
        const Catalog& catalog, std::uint32_t seed,
        const std::vector<int>& base_selection = {}) {
    std::vector<int> selection(catalog.by_agent.size(), -1);
    if (base_selection.size() == selection.size()) selection = base_selection;
    int first_eligible = -1;
    bool changed = false;
    for (std::size_t agent = 0; agent < catalog.by_agent.size(); ++agent) {
        const auto& routes = catalog.by_agent[agent];
        if (routes.empty()) continue;
        if (first_eligible < 0) first_eligible = static_cast<int>(agent);
        const std::uint64_t mixed = mix_seed(
            (static_cast<std::uint64_t>(seed) << 32U) ^ agent);
        if (mixed % kActivationModulus != 0) continue;
        const int selected = static_cast<int>(mixed % routes.size());
        changed = changed || selected != selection[agent];
        selection[agent] = selected;
    }
    if (first_eligible >= 0 && !changed) {
        const auto& routes = catalog.by_agent[first_eligible];
        const int base = selection[first_eligible];
        if (base < 0) {
            selection[first_eligible] = static_cast<int>(
                mix_seed(seed) % routes.size());
        } else if (routes.size() > 1) {
            const int offset = 1 + static_cast<int>(
                mix_seed(seed) % (routes.size() - 1));
            selection[first_eligible] =
                (base + offset) % static_cast<int>(routes.size());
        }
    }
    return selection;
}

inline std::optional<Route> find_rebased_route(
        const Catalog& catalog, int agent, const Route& committed) {
    if (agent < 0 || agent >= static_cast<int>(catalog.by_agent.size())) {
        return std::nullopt;
    }
    const auto& routes = catalog.by_agent[static_cast<std::size_t>(agent)];
    const auto match = std::find_if(
        routes.begin(), routes.end(), [&](const Route& route) {
            return route.agent == committed.agent &&
                   route.task_id == committed.task_id &&
                   route.task_generation == committed.task_generation &&
                   route.selected_portal == committed.selected_portal &&
                   route.from_zone == committed.from_zone &&
                   route.to_zone == committed.to_zone;
        });
    return match == routes.end() ? std::nullopt
                                 : std::optional<Route>(*match);
}

inline std::optional<Route> rebase_committed_suffix(
        const Route& committed, int current_cell) {
    const auto current = std::find(
        committed.cells.begin(), committed.cells.end(), current_cell);
    if (current == committed.cells.end() ||
        current + 1 == committed.cells.end()) {
        return std::nullopt;
    }
    Route rebased = committed;
    rebased.cells.assign(current, committed.cells.end());
    return rebased;
}

inline int selection_diff_count(const std::vector<int>& candidate,
                                const std::vector<int>& incumbent) {
    const std::size_t agents = std::max(candidate.size(), incumbent.size());
    int changed = 0;
    for (std::size_t agent = 0; agent < agents; ++agent) {
        const int candidate_route = agent < candidate.size()
            ? candidate[agent] : -1;
        const int incumbent_route = agent < incumbent.size()
            ? incumbent[agent] : -1;
        changed += candidate_route != incumbent_route;
    }
    return changed;
}

inline int single_changed_agent(const std::vector<int>& candidate,
                                const std::vector<int>& incumbent) {
    const std::size_t agents = std::max(candidate.size(), incumbent.size());
    int changed_agent = -1;
    for (std::size_t agent = 0; agent < agents; ++agent) {
        const int candidate_route = agent < candidate.size()
            ? candidate[agent] : -1;
        const int incumbent_route = agent < incumbent.size()
            ? incumbent[agent] : -1;
        if (candidate_route == incumbent_route) continue;
        if (changed_agent >= 0) return -1;
        changed_agent = static_cast<int>(agent);
    }
    return changed_agent;
}

inline bool commitment_is_live(const Route& route, int task_id,
                               int task_generation, int current_cell) {
    if (route.cells.empty() || route.task_id != task_id ||
        route.task_generation != task_generation ||
        current_cell == route.join_cell) {
        return false;
    }
    const auto current = std::find(
        route.cells.begin(), route.cells.end(), current_cell);
    return current != route.cells.end() && current + 1 != route.cells.end();
}

inline int advance_cursor(const Route& route, int cursor, int current_cell) {
    if (route.cells.empty()) return -1;
    const int begin = std::max(0, cursor);
    for (int index = begin; index < static_cast<int>(route.cells.size());
         ++index) {
        if (route.cells[static_cast<std::size_t>(index)] != current_cell) {
            continue;
        }
        return index + 1 >= static_cast<int>(route.cells.size()) ? -1 : index;
    }
    return begin < static_cast<int>(route.cells.size()) ? begin : -1;
}

inline int route_heuristic(const Route& route, int cursor, int cell, int cols) {
    if (cursor < 0 || cols <= 0 || route.cells.empty()) return -1;
    const int last = static_cast<int>(route.cells.size()) - 1;
    const int next = std::min(last, cursor + 1);
    const int waypoint = route.cells[static_cast<std::size_t>(next)];
    const int approach = std::abs(cell / cols - waypoint / cols) +
                         std::abs(cell % cols - waypoint % cols);
    return approach + last - next;
}

}  // namespace DPFork::PortalRoutes
