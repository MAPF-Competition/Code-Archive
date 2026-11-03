#pragma once

// Conflict-closed installation of a local door-recovery prefix. The recovery
// planner produces a legal full-fleet plan, while production keeps incumbent
// actions for agents outside the detected queue. If those two plans intersect,
// include only the incumbent blockers required to make the installed prefix
// legal. A large closure fails closed instead of becoming a fleet-wide rewrite.

#include <algorithm>
#include <cstdint>
#include <utility>
#include <vector>

#include "lacam_grid.h"
#include "lacam_state.h"

namespace DPFork {
namespace DoorJam {

// A room doorway can accumulate well over sixteen agents.  The closure remains
// local to one service lease, but must be large enough to carry the whole queue
// and its immediate incumbent blocker chain.
inline constexpr int kMaximumRecoveryClosureAgents = 64;

using RecoveryActionRows =
    std::vector<std::vector<Lacam::Action>>;

struct RecoveryClosureInspection {
    bool valid = false;
    std::vector<int> additions;
};

inline bool advance_recovery_state(const Lacam::Grid& grid,
                                   const Lacam::State& current,
                                   Lacam::Action action,
                                   Lacam::State& next) {
    next = current;
    if (action == Lacam::CR) {
        next.ori = Lacam::rotate_cw(current.ori);
    } else if (action == Lacam::CCR) {
        next.ori = Lacam::rotate_ccw(current.ori);
    } else if (action == Lacam::FW) {
        next.loc = grid.forward_cell(current.loc, current.ori);
        if (next.loc < 0) return false;
    } else if (action != Lacam::W) {
        return false;
    }
    return true;
}

inline bool add_recovery_conflict(
        int first, int second, const std::vector<std::uint8_t>& selected,
        std::vector<int>& additions) {
    if (selected[first] == selected[second]) return false;
    const int addition = selected[first] ? second : first;
    if (std::find(additions.begin(), additions.end(), addition) ==
        additions.end()) {
        additions.push_back(addition);
    }
    return true;
}

inline RecoveryClosureInspection inspect_recovery_closure(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const RecoveryActionRows& incumbent,
        const RecoveryActionRows& recovery,
        const std::vector<std::uint8_t>& selected, int steps) {
    Lacam::Config current = starts;
    for (int tick = 0; tick < steps; ++tick) {
        Lacam::Config next(starts.size());
        std::vector<int> current_owner(grid.cells(), -1);
        std::vector<int> next_owner(grid.cells(), -1);
        std::vector<int> additions;
        for (std::size_t agent = 0; agent < starts.size(); ++agent) {
            const auto& row = selected[agent] ? recovery[agent]
                                               : incumbent[agent];
            if (!advance_recovery_state(
                    grid, current[agent], row[tick], next[agent])) return {};
            current_owner[current[agent].loc] = static_cast<int>(agent);
            const int owner = next_owner[next[agent].loc];
            if (owner >= 0 && !add_recovery_conflict(
                    owner, static_cast<int>(agent), selected, additions)) {
                return {};
            }
            next_owner[next[agent].loc] = static_cast<int>(agent);
        }
        for (std::size_t agent = 0; agent < starts.size(); ++agent) {
            const int owner = current_owner[next[agent].loc];
            if (owner >= 0 && owner != static_cast<int>(agent) &&
                next[owner].loc == current[agent].loc &&
                !add_recovery_conflict(
                    owner, static_cast<int>(agent), selected, additions)) {
                return {};
            }
        }
        if (!additions.empty()) return {true, std::move(additions)};
        current = std::move(next);
    }
    return {true, {}};
}

inline bool valid_recovery_merge_input(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const RecoveryActionRows& incumbent,
        const RecoveryActionRows& recovery,
        const std::vector<int>& recovery_agents, int steps) {
    if (starts.empty() || incumbent.size() != starts.size() ||
        recovery.size() != starts.size() || recovery_agents.empty() ||
        steps <= 0) return false;
    for (std::size_t agent = 0; agent < starts.size(); ++agent) {
        if (!grid.is_free(starts[agent].loc) || starts[agent].ori < 0 ||
            starts[agent].ori > 3 ||
            incumbent[agent].size() < static_cast<std::size_t>(steps) ||
            recovery[agent].size() < static_cast<std::size_t>(steps)) {
            return false;
        }
    }
    return true;
}

inline RecoveryActionRows compose_recovery_merge(
        const RecoveryActionRows& incumbent,
        const RecoveryActionRows& recovery,
        const std::vector<std::uint8_t>& selected, int steps) {
    RecoveryActionRows merged(incumbent.size());
    for (std::size_t agent = 0; agent < incumbent.size(); ++agent) {
        const auto& row = selected[agent] ? recovery[agent]
                                          : incumbent[agent];
        merged[agent].assign(row.begin(), row.begin() + steps);
    }
    return merged;
}

inline RecoveryActionRows merge_recovery_actions(
        const Lacam::Grid& grid, const Lacam::Config& starts,
        const RecoveryActionRows& incumbent,
        const RecoveryActionRows& recovery,
        const std::vector<int>& recovery_agents, int steps) {
    if (!valid_recovery_merge_input(
            grid, starts, incumbent, recovery, recovery_agents, steps)) {
        return {};
    }
    std::vector<std::uint8_t> selected(starts.size(), 0);
    int selected_count = 0;
    for (int agent : recovery_agents) {
        if (agent < 0 || static_cast<std::size_t>(agent) >= starts.size()) {
            return {};
        }
        if (!selected[agent]) ++selected_count;
        selected[agent] = 1;
    }
    if (selected_count > kMaximumRecoveryClosureAgents) return {};
    while (selected_count <= kMaximumRecoveryClosureAgents) {
        const RecoveryClosureInspection inspection = inspect_recovery_closure(
            grid, starts, incumbent, recovery, selected, steps);
        if (!inspection.valid) return {};
        if (inspection.additions.empty()) {
            return compose_recovery_merge(
                incumbent, recovery, selected, steps);
        }
        if (selected_count + static_cast<int>(inspection.additions.size()) >
            kMaximumRecoveryClosureAgents) return {};
        for (int agent : inspection.additions) {
            if (!selected[agent]) ++selected_count;
            selected[agent] = 1;
        }
    }
    return {};
}

}  // namespace DoorJam
}  // namespace DPFork
