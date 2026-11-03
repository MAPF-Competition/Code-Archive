#pragma once
// The STABLE IDENTITY of an LLLG search configuration. Framework-FREE.
//
// WHY THIS IS NOT A CONVENIENCE HASH. Two consumers depend on it being exactly as
// fine as the physics, and no finer:
//
//   * LaCAM's EXPLORED set PRUNES on it. A key coarser than the state that determines
//     a robot's successors would discard a configuration the search never visited. In
//     an oriented model, cells alone are coarser: a robot leaves its cell only by FW
//     along the way it faces, so the same fleet facing different ways has different
//     children. Orientation is therefore part of the key, not metadata.
//   * The lifelong WARM START reuses a suffix of the previously accepted plan. If the
//     key ignored the task generation, a suffix could survive a goal-identity change
//     and carry robots toward errands that no longer exist. The generation is part of
//     the key.
//
// And one thing the key must NOT see: the order the caller's snapshot loop appended
// the fleet in, or where it allocated the vector. The digest is canonicalized by
// robot_id, so a permuted snapshot of one fleet is one node.
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "../../core/robot_state.h"  // RobotState
#include "types.h"                   // the FNV-1a discipline shared with map_signature

namespace atlas {

// FNV-1a 64 over (per robot, in ascending robot_id: robot_id, cell, orientation,
// arrived) and then the task generation. `arrived` must cover the fleet exactly: a
// short vector is REFUSED, never padded with a guessed bit.
std::uint64_t configuration_digest(const std::vector<RobotState>& states,
                                   const std::vector<char>& arrived,
                                   std::uint64_t task_generation);

// The identity of the GOAL VECTOR a search rooted on. Positional: goal_cell[i] is
// robot i's errand, so swapping two robots' errands is a different generation. -1
// (no errand) is a value, not a hole.
std::uint64_t task_generation_digest(const std::vector<int>& goal_cell);

}  // namespace atlas
