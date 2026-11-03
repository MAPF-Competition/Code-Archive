#pragma once

// Candidate-local physical route families for the room anytime planner.
// This header is framework-free and deterministic. It discovers doors that
// connect the same pair of room zones and builds a bounded local stitch from
// an agent's current cell, through an alternative door, back onto the existing
// guide. Failure returns no route, which preserves the incumbent guide exactly.

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <numeric>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace DPFork::PortalRoutes {

struct Grid {
    int rows = 0;
    int cols = 0;
    std::vector<unsigned char> walk;
    std::vector<unsigned char> door;
    std::vector<int> zone;
};

struct Portal {
    int cell = -1;
    int zone_low = -1;
    int zone_high = -1;
};

struct Route {
    int agent = -1;
    int task_id = -1;
    int task_generation = -1;
    int base_portal = -1;
    int selected_portal = -1;
    int join_cell = -1;
    int from_zone = -1;
    int to_zone = -1;
    std::vector<int> cells;
};

struct Approach {
    int agent = -1;
    int base_portal = -1;
    int from_zone = -1;
    int to_zone = -1;
    int distance = 0;
};

struct Catalog {
    std::vector<std::vector<Route>> by_agent;
};

constexpr int kMaxAlternatives = 3;
constexpr int kExpansionLimit = 500;
constexpr std::uint64_t kActivationModulus = 4;
constexpr int kDoorQueueRadius = 5;
constexpr int kDoorCapacityPerStep = 1;

struct DoorDemand {
    int portal = -1;
    int direction = 0;
    int arrival_step = -1;
};

struct DoorLoadSnapshot {
    int horizon_steps = 0;
    std::vector<DoorDemand> base_by_agent;
};

struct DoorCapacityValue {
    long long overload_area = 0;
    long long opposing_area = 0;
    long long demand_square = 0;
    int peak_queue = 0;
    long long queue_hold_area = 0;
    long long door_occupancy_area = 0;
    long long door_wait_area = 0;
};

struct SelectionPolicy {
    int activation_modulus = static_cast<int>(kActivationModulus);
};

inline bool catalog_has_routes(const Catalog& catalog) {
    return std::any_of(catalog.by_agent.begin(), catalog.by_agent.end(),
                       [](const std::vector<Route>& routes) {
                           return !routes.empty();
                       });
}

inline bool valid_cell(const Grid& grid, int cell) {
    return grid.rows > 0 && grid.cols > 0 && cell >= 0 &&
           cell < grid.rows * grid.cols &&
           static_cast<std::size_t>(cell) < grid.walk.size();
}

inline std::array<int, 4> neighbors(const Grid& grid, int cell) {
    const int row = cell / grid.cols;
    const int col = cell % grid.cols;
    return {col + 1 < grid.cols ? cell + 1 : -1,
            row + 1 < grid.rows ? cell + grid.cols : -1,
            col > 0 ? cell - 1 : -1,
            row > 0 ? cell - grid.cols : -1};
}

inline std::pair<int, int> normalized_pair(int first, int second) {
    return first < second ? std::make_pair(first, second)
                          : std::make_pair(second, first);
}

inline std::vector<int> adjacent_non_door_zones(const Grid& grid, int cell) {
    std::vector<int> zones;
    for (int next : neighbors(grid, cell)) {
        if (!valid_cell(grid, next) || grid.walk[next] == 0 ||
            grid.door[next] != 0 || grid.zone[next] < 0) {
            continue;
        }
        zones.push_back(grid.zone[next]);
    }
    std::sort(zones.begin(), zones.end());
    zones.erase(std::unique(zones.begin(), zones.end()), zones.end());
    return zones;
}

inline std::vector<Portal> discover_portals(const Grid& grid) {
    std::vector<Portal> portals;
    const std::size_t cells = std::min(
        {grid.walk.size(), grid.door.size(), grid.zone.size()});
    for (std::size_t index = 0; index < cells; ++index) {
        if (grid.walk[index] == 0 || grid.door[index] == 0) continue;
        const std::vector<int> zones =
            adjacent_non_door_zones(grid, static_cast<int>(index));
        if (zones.size() != 2 || zones[0] == zones[1]) continue;
        portals.push_back({static_cast<int>(index), zones[0], zones[1]});
    }
    return portals;
}

inline std::vector<int> alternative_portals(
        const std::vector<Portal>& portals, int from_zone, int to_zone,
        int base_portal, int limit) {
    std::vector<int> alternatives;
    if (from_zone < 0 || to_zone < 0 || from_zone == to_zone || limit <= 0) {
        return alternatives;
    }
    const auto expected = normalized_pair(from_zone, to_zone);
    for (const Portal& portal : portals) {
        if (portal.cell == base_portal ||
            normalized_pair(portal.zone_low, portal.zone_high) != expected) {
            continue;
        }
        alternatives.push_back(portal.cell);
    }
    std::sort(alternatives.begin(), alternatives.end());
    if (static_cast<int>(alternatives.size()) > limit) {
        alternatives.resize(static_cast<std::size_t>(limit));
    }
    return alternatives;
}

inline bool allowed_in_zone(const Grid& grid, int cell, int zone,
                            int selected_portal) {
    return valid_cell(grid, cell) && grid.walk[cell] != 0 &&
           (cell == selected_portal ||
            (static_cast<std::size_t>(cell) < grid.zone.size() &&
             grid.zone[cell] == zone && grid.door[cell] == 0));
}

inline std::vector<int> reconstruct_path(
        const std::unordered_map<int, int>& parent, int start, int goal) {
    std::vector<int> reversed;
    int cell = goal;
    while (cell != start) {
        reversed.push_back(cell);
        const auto found = parent.find(cell);
        if (found == parent.end()) return {};
        cell = found->second;
    }
    reversed.push_back(start);
    return std::vector<int>(reversed.rbegin(), reversed.rend());
}

inline std::vector<int> bounded_zone_path(
        const Grid& grid, int start, int goal, int zone, int selected_portal,
        int expansion_limit, int& expansions) {
    if (!allowed_in_zone(grid, start, zone, selected_portal) ||
        !allowed_in_zone(grid, goal, zone, selected_portal)) {
        return {};
    }
    std::deque<int> open = {start};
    std::unordered_map<int, int> parent;
    parent.reserve(static_cast<std::size_t>(std::max(1, expansion_limit)));
    parent.emplace(start, start);
    while (!open.empty() && expansions < expansion_limit) {
        const int cell = open.front();
        open.pop_front();
        ++expansions;
        if (cell == goal) return reconstruct_path(parent, start, goal);
        for (int next : neighbors(grid, cell)) {
            if (!allowed_in_zone(grid, next, zone, selected_portal) ||
                parent.find(next) != parent.end()) {
                continue;
            }
            parent.emplace(next, cell);
            open.push_back(next);
        }
    }
    return {};
}

inline std::vector<int> join_candidates(
        const Grid& grid, const std::vector<int>& guide, int base_portal,
        int selected_portal, int to_zone) {
    const auto base = std::find(guide.begin(), guide.end(), base_portal);
    if (base == guide.end()) return {};
    std::vector<std::pair<int, int>> ranked;
    for (auto cursor = base + 1; cursor != guide.end(); ++cursor) {
        const int cell = *cursor;
        if (!valid_cell(grid, cell) || grid.door[cell] != 0 ||
            grid.zone[cell] != to_zone) {
            continue;
        }
        const int distance = std::abs(cell / grid.cols -
                                      selected_portal / grid.cols) +
                             std::abs(cell % grid.cols -
                                      selected_portal % grid.cols);
        ranked.emplace_back(distance, cell);
    }
    std::stable_sort(ranked.begin(), ranked.end());
    std::vector<int> cells;
    for (const auto& item : ranked) cells.push_back(item.second);
    return cells;
}

inline std::optional<Route> build_stitched_route(
        const Grid& grid, int agent, int task_id, int task_generation, int start,
        const std::vector<int>& base_guide, int base_portal,
        int selected_portal, int from_zone, int to_zone,
        int expansion_limit) {
    if (expansion_limit <= 0 || selected_portal == base_portal) return std::nullopt;
    int expansions = 0;
    const std::vector<int> approach = bounded_zone_path(
        grid, start, selected_portal, from_zone, selected_portal,
        expansion_limit, expansions);
    if (approach.empty()) return std::nullopt;
    for (int join : join_candidates(
             grid, base_guide, base_portal, selected_portal, to_zone)) {
        const std::vector<int> departure = bounded_zone_path(
            grid, selected_portal, join, to_zone, selected_portal,
            expansion_limit, expansions);
        if (departure.empty()) continue;
        std::vector<int> cells = approach;
        cells.insert(cells.end(), departure.begin() + 1, departure.end());
        return Route{agent, task_id, task_generation, base_portal,
                     selected_portal, join,
                     from_zone, to_zone, std::move(cells)};
    }
    return std::nullopt;
}

inline std::uint64_t mix_seed(std::uint64_t value) {
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27U)) * 0x94d049bb133111ebULL;
    return value ^ (value >> 31U);
}

inline int select_portal(const std::vector<int>& alternatives, int agent,
                         std::uint32_t seed) {
    if (alternatives.empty()) return -1;
    const std::uint64_t mixed = mix_seed(
        (static_cast<std::uint64_t>(seed) << 32U) ^
        static_cast<std::uint32_t>(agent));
    return alternatives[mixed % alternatives.size()];
}

inline Catalog build_catalog(
        const Grid& grid, const std::vector<int>& starts,
        const std::vector<int>& task_ids,
        const std::vector<int>& task_generations,
        const std::vector<std::vector<int>>& guides,
        const std::vector<Approach>& approaches, int max_alternatives,
        int expansion_limit) {
    Catalog catalog;
    catalog.by_agent.resize(starts.size());
    const std::vector<Portal> portals = discover_portals(grid);
    for (const Approach& approach : approaches) {
        if (approach.agent < 0 ||
            approach.agent >= static_cast<int>(starts.size()) ||
            approach.agent >= static_cast<int>(task_ids.size()) ||
            approach.agent >= static_cast<int>(task_generations.size()) ||
            approach.agent >= static_cast<int>(guides.size())) {
            continue;
        }
        const std::vector<int> alternatives = alternative_portals(
            portals, approach.from_zone, approach.to_zone,
            approach.base_portal, max_alternatives);
        for (int selected : alternatives) {
            const auto route = build_stitched_route(
                grid, approach.agent, task_ids[approach.agent],
                task_generations[approach.agent],
                starts[approach.agent], guides[approach.agent],
                approach.base_portal, selected, approach.from_zone,
                approach.to_zone, expansion_limit);
            if (route.has_value()) {
                catalog.by_agent[approach.agent].push_back(*route);
            }
        }
    }
    return catalog;
}

inline const Route* selected_route(const Catalog& catalog,
                                   const std::vector<int>& selection,
                                   int agent) {
    if (agent < 0 || agent >= static_cast<int>(catalog.by_agent.size()) ||
        agent >= static_cast<int>(selection.size())) {
        return nullptr;
    }
    const int route_index = selection[agent];
    const auto& routes = catalog.by_agent[agent];
    if (route_index < 0 || route_index >= static_cast<int>(routes.size())) {
        return nullptr;
    }
    return &routes[route_index];
}

inline int demand_direction(int from_zone, int to_zone) {
    if (from_zone < 0 || to_zone < 0 || from_zone == to_zone) return -1;
    return from_zone <= to_zone ? 0 : 1;
}

inline int queued_arrival_step(int distance, int horizon_steps) {
    if (distance < 0 || horizon_steps <= 0) return -1;
    const int arrival = distance <= kDoorQueueRadius
        ? 0 : distance - kDoorQueueRadius;
    return arrival < horizon_steps ? arrival : -1;
}

inline int route_steps_to_portal(const Route& route) {
    const auto portal = std::find(
        route.cells.begin(), route.cells.end(), route.selected_portal);
    return portal == route.cells.end()
        ? -1 : static_cast<int>(portal - route.cells.begin());
}

inline DoorDemand route_demand(const Route& route, int horizon_steps) {
    const int distance = route_steps_to_portal(route);
    if (distance < 0) return {};
    return {route.selected_portal,
            demand_direction(route.from_zone, route.to_zone),
            queued_arrival_step(distance, horizon_steps)};
}

inline int non_door_zone(const std::vector<unsigned char>& door_mask,
                         const std::vector<int>& zone_by_cell, int cell) {
    if (cell < 0 || static_cast<std::size_t>(cell) >= door_mask.size() ||
        static_cast<std::size_t>(cell) >= zone_by_cell.size() ||
        door_mask[static_cast<std::size_t>(cell)] != 0) {
        return -1;
    }
    return zone_by_cell[static_cast<std::size_t>(cell)];
}

inline std::vector<DoorDemand> realized_door_demands(
        const std::vector<int>& path,
        const std::vector<unsigned char>& door_mask,
        const std::vector<int>& zone_by_cell, int horizon_steps) {
    std::vector<DoorDemand> demands;
    const int final_index = std::min(
        std::max(0, horizon_steps),
        std::max(0, static_cast<int>(path.size()) - 1));
    for (int entry = 1; entry <= final_index; ++entry) {
        const int portal = path[static_cast<std::size_t>(entry)];
        const int previous = path[static_cast<std::size_t>(entry - 1)];
        if (portal < 0 || previous < 0 ||
            static_cast<std::size_t>(portal) >= door_mask.size() ||
            static_cast<std::size_t>(previous) >= door_mask.size() ||
            door_mask[static_cast<std::size_t>(portal)] == 0 ||
            door_mask[static_cast<std::size_t>(previous)] != 0) {
            continue;
        }
        const int from_zone = non_door_zone(
            door_mask, zone_by_cell, previous);
        int to_zone = -1;
        for (int index = entry + 1; index <= final_index; ++index) {
            to_zone = non_door_zone(
                door_mask, zone_by_cell,
                path[static_cast<std::size_t>(index)]);
            if (to_zone >= 0) break;
        }
        demands.push_back({
            portal, demand_direction(from_zone, to_zone),
            queued_arrival_step(entry, horizon_steps)});
        break;
    }
    return demands;
}

inline DoorLoadSnapshot build_door_load_snapshot(
        const std::vector<Approach>& approaches, const Catalog& catalog,
        int horizon_steps) {
    DoorLoadSnapshot snapshot;
    snapshot.horizon_steps = std::max(0, horizon_steps);
    std::size_t agents = catalog.by_agent.size();
    for (const Approach& approach : approaches) {
        if (approach.agent >= 0) {
            agents = std::max(
                agents, static_cast<std::size_t>(approach.agent + 1));
        }
    }
    snapshot.base_by_agent.assign(agents, {});
    for (const Approach& approach : approaches) {
        if (approach.agent < 0 ||
            approach.agent >= static_cast<int>(agents)) {
            continue;
        }
        snapshot.base_by_agent[static_cast<std::size_t>(approach.agent)] = {
            approach.base_portal,
            demand_direction(approach.from_zone, approach.to_zone),
            queued_arrival_step(
                approach.distance, snapshot.horizon_steps)};
    }
    return snapshot;
}

struct DoorTimeline {
    std::array<std::vector<int>, 2> arrivals;
};

inline void add_demand(std::unordered_map<int, DoorTimeline>& timelines,
                       const DoorDemand& demand, int horizon_steps) {
    if (demand.portal < 0 || demand.direction < 0 ||
        demand.direction >= 2 || demand.arrival_step < 0 ||
        demand.arrival_step >= horizon_steps) {
        return;
    }
    DoorTimeline& timeline = timelines[demand.portal];
    for (std::vector<int>& arrivals : timeline.arrivals) {
        if (arrivals.empty()) {
            arrivals.assign(static_cast<std::size_t>(horizon_steps), 0);
        }
    }
    ++timeline.arrivals[static_cast<std::size_t>(demand.direction)]
                       [static_cast<std::size_t>(demand.arrival_step)];
}

inline DoorCapacityValue score_door_timelines(
        const std::unordered_map<int, DoorTimeline>& timelines,
        int horizon_steps) {
    DoorCapacityValue result;
    for (const auto& item : timelines) {
        const DoorTimeline& timeline = item.second;
        int queued[2] = {0, 0};
        int demand_count = 0;
        for (int step = 0; step < horizon_steps; ++step) {
            for (int direction = 0; direction < 2; ++direction) {
                const int arrivals = timeline.arrivals[direction]
                    [static_cast<std::size_t>(step)];
                queued[direction] += arrivals;
                demand_count += arrivals;
            }
            result.opposing_area += std::min(queued[0], queued[1]);
            const int total = queued[0] + queued[1];
            result.peak_queue = std::max(result.peak_queue, total);
            int service = std::min(kDoorCapacityPerStep, total);
            while (service-- > 0) {
                --queued[queued[1] > queued[0] ? 1 : 0];
            }
            result.overload_area += queued[0] + queued[1];
        }
        result.demand_square +=
            static_cast<long long>(demand_count) * demand_count;
    }
    return result;
}

inline DoorCapacityValue evaluate_door_capacity(
        const DoorLoadSnapshot& snapshot, const Catalog& catalog,
        const std::vector<int>& selection) {
    if (snapshot.horizon_steps <= 0) return {};
    std::unordered_map<int, DoorTimeline> timelines;
    timelines.reserve(snapshot.base_by_agent.size());
    for (std::size_t agent = 0;
         agent < snapshot.base_by_agent.size(); ++agent) {
        const Route* route = selected_route(
            catalog, selection, static_cast<int>(agent));
        const DoorDemand demand = route == nullptr
            ? snapshot.base_by_agent[agent]
            : route_demand(*route, snapshot.horizon_steps);
        add_demand(timelines, demand, snapshot.horizon_steps);
    }
    return score_door_timelines(timelines, snapshot.horizon_steps);
}

inline std::vector<int> door_entry_indices(
        const std::vector<int>& path,
        const std::vector<unsigned char>& door_mask, int horizon_steps) {
    std::vector<int> entries;
    const int final_index = std::min(
        std::max(0, horizon_steps),
        std::max(0, static_cast<int>(path.size()) - 1));
    for (int index = 1; index <= final_index; ++index) {
        const int cell = path[static_cast<std::size_t>(index)];
        const int previous = path[static_cast<std::size_t>(index - 1)];
        if (cell >= 0 && previous >= 0 &&
            static_cast<std::size_t>(cell) < door_mask.size() &&
            static_cast<std::size_t>(previous) < door_mask.size() &&
            door_mask[static_cast<std::size_t>(cell)] != 0 &&
            door_mask[static_cast<std::size_t>(previous)] == 0) {
            entries.push_back(index);
        }
    }
    return entries;
}

inline bool realized_wait_at(
        const std::vector<int>& path,
        const std::vector<unsigned char>* waiting_ticks, int path_index) {
    if (path_index <= 0 ||
        static_cast<std::size_t>(path_index) >= path.size()) {
        return false;
    }
    if (waiting_ticks == nullptr) {
        return path[static_cast<std::size_t>(path_index)] ==
               path[static_cast<std::size_t>(path_index - 1)];
    }
    const std::size_t tick = static_cast<std::size_t>(path_index - 1);
    return tick < waiting_ticks->size() && (*waiting_ticks)[tick] != 0;
}

inline long long realized_queue_hold_area(
        const std::vector<int>& path,
        const std::vector<unsigned char>& door_mask, int horizon_steps,
        const std::vector<unsigned char>* waiting_ticks = nullptr) {
    const int final_index = std::min(
        std::max(0, horizon_steps),
        std::max(0, static_cast<int>(path.size()) - 1));
    std::vector<unsigned char> priced(
        static_cast<std::size_t>(final_index + 1), 0);
    const std::vector<int> entries = door_entry_indices(
        path, door_mask, horizon_steps);
    if (entries.empty()) return 0;
    const int entry = entries.front();
    {
        int moves_from_door = 0;
        for (int index = entry - 1; index > 0; --index) {
            const int cell = path[static_cast<std::size_t>(index)];
            const int previous = path[static_cast<std::size_t>(index - 1)];
            if (realized_wait_at(path, waiting_ticks, index)) {
                priced[static_cast<std::size_t>(index)] = 1;
            } else if (cell != previous &&
                       ++moves_from_door > kDoorQueueRadius) {
                break;
            }
        }
        for (int index = entry + 1; index <= final_index; ++index) {
            const int cell = path[static_cast<std::size_t>(index)];
            if (cell < 0 ||
                static_cast<std::size_t>(cell) >= door_mask.size() ||
                door_mask[static_cast<std::size_t>(cell)] == 0) {
                break;
            }
            priced[static_cast<std::size_t>(index)] =
                static_cast<unsigned char>(realized_wait_at(
                    path, waiting_ticks, index));
        }
    }
    return std::accumulate(priced.begin(), priced.end(), 0LL);
}

inline DoorCapacityValue evaluate_realized_door_capacity(
        const std::vector<std::vector<int>>& paths,
        const std::vector<unsigned char>& door_mask,
        const std::vector<int>& zone_by_cell, int horizon_steps,
        const std::vector<std::vector<unsigned char>>& waiting_ticks = {}) {
    std::unordered_map<int, DoorTimeline> timelines;
    timelines.reserve(paths.size());
    for (const std::vector<int>& path : paths) {
        for (const DoorDemand& demand : realized_door_demands(
                 path, door_mask, zone_by_cell, horizon_steps)) {
            add_demand(timelines, demand, horizon_steps);
        }
    }
    DoorCapacityValue result = score_door_timelines(
        timelines, horizon_steps);
    for (std::size_t agent = 0; agent < paths.size(); ++agent) {
        const std::vector<unsigned char>* waits = agent < waiting_ticks.size()
            ? &waiting_ticks[agent] : nullptr;
        result.queue_hold_area += realized_queue_hold_area(
            paths[agent], door_mask, horizon_steps, waits);
        const int final_index = std::min(
            std::max(0, horizon_steps),
            std::max(0, static_cast<int>(paths[agent].size()) - 1));
        for (int index = 1; index <= final_index; ++index) {
            const int cell = paths[agent][static_cast<std::size_t>(index)];
            const bool on_door =
                cell >= 0 &&
                static_cast<std::size_t>(cell) < door_mask.size() &&
                door_mask[static_cast<std::size_t>(cell)] != 0;
            result.door_occupancy_area += on_door;
            result.door_wait_area +=
                on_door && realized_wait_at(
                    paths[agent], waits, index);
        }
    }
    return result;
}

inline bool door_capacity_better(const DoorCapacityValue& candidate,
                                 const DoorCapacityValue& incumbent) {
    if (candidate.overload_area != incumbent.overload_area) {
        return candidate.overload_area < incumbent.overload_area;
    }
    if (candidate.opposing_area != incumbent.opposing_area) {
        return candidate.opposing_area < incumbent.opposing_area;
    }
    if (candidate.door_occupancy_area != incumbent.door_occupancy_area) {
        return candidate.door_occupancy_area <
               incumbent.door_occupancy_area;
    }
    if (candidate.door_wait_area != incumbent.door_wait_area) {
        return candidate.door_wait_area < incumbent.door_wait_area;
    }
    if (candidate.queue_hold_area != incumbent.queue_hold_area) {
        return candidate.queue_hold_area < incumbent.queue_hold_area;
    }
    if (candidate.demand_square != incumbent.demand_square) {
        return candidate.demand_square < incumbent.demand_square;
    }
    return candidate.peak_queue < incumbent.peak_queue;
}

inline bool door_capacity_equal(const DoorCapacityValue& first,
                                const DoorCapacityValue& second) {
    return first.overload_area == second.overload_area &&
           first.opposing_area == second.opposing_area &&
           first.demand_square == second.demand_square &&
           first.peak_queue == second.peak_queue &&
           first.queue_hold_area == second.queue_hold_area &&
           first.door_occupancy_area == second.door_occupancy_area &&
           first.door_wait_area == second.door_wait_area;
}

inline bool door_capacity_not_worse(const DoorCapacityValue& candidate,
                                    const DoorCapacityValue& incumbent) {
    return candidate.overload_area <= incumbent.overload_area &&
           candidate.opposing_area <= incumbent.opposing_area &&
           candidate.demand_square <= incumbent.demand_square &&
           candidate.peak_queue <= incumbent.peak_queue &&
           candidate.queue_hold_area <= incumbent.queue_hold_area &&
           candidate.door_occupancy_area <=
               incumbent.door_occupancy_area &&
           candidate.door_wait_area <= incumbent.door_wait_area;
}

inline bool door_capacity_dominates(const DoorCapacityValue& candidate,
                                    const DoorCapacityValue& incumbent) {
    return door_capacity_not_worse(candidate, incumbent) &&
           !door_capacity_equal(candidate, incumbent);
}

inline long long estimated_door_service_time(
        const DoorCapacityValue& value, int route_steps) {
    if (route_steps < 0) return -1;
    return static_cast<long long>(route_steps) + value.overload_area;
}

// Throughput is service completions per time, not queue shape alone.  The
// analytical door wait area is total queued agent-steps, so adding the changed
// route's travel steps yields a comparable service-time proxy.  Secondary
// congestion components may improve or tie, but never regress.
inline bool door_throughput_proxy_better(
        const DoorCapacityValue& candidate,
        const DoorCapacityValue& incumbent,
        int candidate_route_steps,
        int incumbent_route_steps) {
    const long long candidate_service = estimated_door_service_time(
        candidate, candidate_route_steps);
    const long long incumbent_service = estimated_door_service_time(
        incumbent, incumbent_route_steps);
    return candidate_service >= 0 && incumbent_service >= 0 &&
           candidate_service < incumbent_service &&
           candidate.opposing_area <= incumbent.opposing_area &&
           candidate.demand_square <= incumbent.demand_square &&
           candidate.peak_queue <= incumbent.peak_queue &&
           candidate.queue_hold_area <= incumbent.queue_hold_area &&
           candidate.door_occupancy_area <=
               incumbent.door_occupancy_area &&
           candidate.door_wait_area <= incumbent.door_wait_area;
}

inline std::vector<std::vector<int>> single_route_improvements(
        const Catalog& catalog, const std::vector<int>& base_selection,
        const DoorLoadSnapshot& load) {
    std::vector<int> base(catalog.by_agent.size(), -1);
    if (base_selection.size() == base.size()) base = base_selection;
    const DoorCapacityValue base_value = evaluate_door_capacity(
        load, catalog, base);
    std::vector<std::vector<int>> improvements;
    for (std::size_t agent = 0; agent < catalog.by_agent.size(); ++agent) {
        const int incumbent = base[agent];
        const std::vector<Route>& routes = catalog.by_agent[agent];
        for (std::size_t route = 0; route < routes.size(); ++route) {
            if (static_cast<int>(route) == incumbent) continue;
            std::vector<int> proposal = base;
            proposal[agent] = static_cast<int>(route);
            const DoorCapacityValue value = evaluate_door_capacity(
                load, catalog, proposal);
            if (door_capacity_dominates(value, base_value)) {
                improvements.push_back(std::move(proposal));
            }
        }
    }
    return improvements;
}

// A deferred executor lease must have one causal treatment unit. Returning a
// single-agent route delta prevents a fleet-level p90 gain from admitting
// unrelated (and potentially harmful) route changes bundled in the same
// candidate. Different seeds still cover the complete marginal-improvement
// set, while an empty set is an exact incumbent fallback.
inline std::vector<int> select_single_route(
        const Catalog& catalog, std::uint32_t seed,
        const std::vector<int>& base_selection,
        const DoorLoadSnapshot& load) {
    std::vector<int> base(catalog.by_agent.size(), -1);
    if (base_selection.size() == base.size()) base = base_selection;
    const std::vector<std::vector<int>> improvements =
        single_route_improvements(catalog, base, load);
    if (improvements.empty()) return base;
    return improvements[mix_seed(seed) % improvements.size()];
}

inline std::vector<int> select_routes(
        const Catalog& catalog, std::uint32_t seed,
        const std::vector<int>& base_selection,
        const DoorLoadSnapshot& load, const SelectionPolicy& raw_policy = {}) {
    std::vector<int> selection(catalog.by_agent.size(), -1);
    if (base_selection.size() == selection.size()) selection = base_selection;
    const int activation_modulus = std::max(1, raw_policy.activation_modulus);
    DoorCapacityValue current = evaluate_door_capacity(
        load, catalog, selection);
    for (std::size_t agent = 0; agent < catalog.by_agent.size(); ++agent) {
        const std::vector<Route>& routes = catalog.by_agent[agent];
        if (routes.empty()) continue;
        const std::uint64_t mixed = mix_seed(
            (static_cast<std::uint64_t>(seed) << 32U) ^ agent);
        if (mixed % static_cast<std::uint64_t>(activation_modulus) != 0) {
            continue;
        }
        const int start = static_cast<int>(mixed % routes.size());
        int best_index = selection[agent];
        DoorCapacityValue best = current;
        for (std::size_t offset = 0; offset < routes.size(); ++offset) {
            const int route_index = static_cast<int>(
                (static_cast<std::size_t>(start) + offset) % routes.size());
            std::vector<int> proposal = selection;
            proposal[agent] = route_index;
            const DoorCapacityValue value = evaluate_door_capacity(
                load, catalog, proposal);
            if (door_capacity_dominates(value, best)) {
                best = value;
                best_index = route_index;
            }
        }
        selection[agent] = best_index;
        current = best;
    }
    return selection;
}

}  // namespace DPFork::PortalRoutes
