#include "config_key.h"

#include <algorithm>
#include <cstddef>

namespace atlas {
namespace {

// The per-robot key, in the exact order it is mixed. Sorting on this struct gives a
// TOTAL order on integers alone -- no address, no allocation order, no float, no
// wall-clock -- so the canonical form of a fleet is reproducible byte for byte.
struct RobotKey {
    int robot_id;
    int cell;
    int orientation;
    std::uint8_t arrived;

    bool operator<(const RobotKey& o) const {
        if (robot_id != o.robot_id) return robot_id < o.robot_id;
        if (cell != o.cell) return cell < o.cell;
        if (orientation != o.orientation) return orientation < o.orientation;
        return arrived < o.arrived;
    }
};

}  // namespace

std::uint64_t configuration_digest(const std::vector<RobotState>& states,
                                   const std::vector<char>& arrived,
                                   std::uint64_t task_generation) {
    if (states.size() != arrived.size()) {
        throw std::invalid_argument(
            "atlas::configuration_digest: arrived must cover the fleet exactly");
    }

    std::vector<RobotKey> keys;
    keys.reserve(states.size());
    for (std::size_t i = 0; i < states.size(); ++i) {
        RobotKey k;
        k.robot_id = states[i].robot_id();
        k.cell = states[i].cell();
        k.orientation = states[i].orientation();
        k.arrived = arrived[i] != 0 ? std::uint8_t{1} : std::uint8_t{0};
        keys.push_back(k);
    }
    // Canonicalize by robot_id. The (cell, orientation, arrived) tail of the comparator
    // keeps the order total even if a caller ever hands over a duplicated id, so the
    // digest is still a function of the multiset rather than of std::sort's tie order.
    std::sort(keys.begin(), keys.end());

    std::uint64_t h = kLllgFnvOffsetBasis;
    // The count is mixed first so a shorter fleet never hashes as a prefix of a longer.
    h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(keys.size()));
    for (const RobotKey& k : keys) {
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(static_cast<std::int64_t>(k.robot_id)));
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(static_cast<std::int64_t>(k.cell)));
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(static_cast<std::int64_t>(k.orientation)));
        h = lllg_fnv1a_byte(h, k.arrived);
    }
    h = lllg_fnv1a_u64(h, task_generation);
    return h;
}

std::uint64_t task_generation_digest(const std::vector<int>& goal_cell) {
    std::uint64_t h = kLllgFnvOffsetBasis;
    h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(goal_cell.size()));
    for (std::size_t i = 0; i < goal_cell.size(); ++i) {
        // Positional: the fleet index is mixed with the errand, so a goal vector is a
        // vector, not a set. Swapping two robots' errands is a different generation.
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(i));
        h = lllg_fnv1a_u64(
            h, static_cast<std::uint64_t>(static_cast<std::int64_t>(goal_cell[i])));
    }
    return h;
}

}  // namespace atlas
