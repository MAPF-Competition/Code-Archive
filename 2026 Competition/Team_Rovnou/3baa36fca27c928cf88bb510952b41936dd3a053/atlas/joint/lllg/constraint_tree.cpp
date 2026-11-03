#include "constraint_tree.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "types.h"  // the FNV-1a discipline shared with map_signature / configuration_digest

namespace atlas {

// The admissible set is EXACTLY the PIBT candidate set (joint/pibt.cpp StepSolver): own
// cell, or a free 4-neighbour. It is derived from row/column arithmetic and not from a
// flat index difference, because on a flat grid `cell - 1` is also the last cell of the
// PREVIOUS ROW -- an "adjacency" that would let a robot cross the map edge.
bool valid_forced_claim(const GridView& grid, const std::vector<RobotState>& states, int robot,
                        int cell) {
    if (grid.map == nullptr || grid.rows <= 0 || grid.cols <= 0) return false;
    if (robot < 0 || static_cast<std::size_t>(robot) >= states.size()) return false;

    const int cells = grid.rows * grid.cols;
    if (cell < 0 || cell >= cells) return false;
    if (static_cast<std::size_t>(cells) > grid.map->size()) return false;
    if ((*grid.map)[static_cast<std::size_t>(cell)] == 1) return false;  // wall

    const RobotState& s = states[static_cast<std::size_t>(robot)];
    // A started action is a FACT, not a choice: the tube model carries it to completion
    // whatever any search asks. Constraining it would be planning against the executor.
    if (s.is_committed()) return false;

    const int own = s.cell();
    if (own < 0 || own >= cells) return false;
    if (cell == own) return true;  // a HOLD (which the oriented model may spend rotating)

    const int drow = (cell / grid.cols) - (own / grid.cols);
    const int dcol = (cell % grid.cols) - (own % grid.cols);
    const bool horizontal = drow == 0 && (dcol == 1 || dcol == -1);
    const bool vertical = dcol == 0 && (drow == 1 || drow == -1);
    return horizontal || vertical;
}

std::uint64_t constraint_digest(const std::vector<ForcedClaim>& claims) {
    // Canonicalized by robot id: the identity is the CONTENT, not the path that built
    // it. A node is small (one claim per level), so the copy-and-sort is the cheapest
    // honest way to say that.
    std::vector<ForcedClaim> canonical = claims;
    std::sort(canonical.begin(), canonical.end(), [](const ForcedClaim& a, const ForcedClaim& b) {
        if (a.robot != b.robot) return a.robot < b.robot;
        return a.cell < b.cell;
    });

    std::uint64_t h = kLllgFnvOffsetBasis;
    h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(canonical.size()));
    for (const ForcedClaim& c : canonical) {
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(static_cast<std::int64_t>(c.robot)));
        h = lllg_fnv1a_u64(h, static_cast<std::uint64_t>(static_cast<std::int64_t>(c.cell)));
    }
    return h;
}

ConstraintNodeId ConstraintArena::root() {
    // Node 0 is the root and only root() can append it: child() throws on an unknown
    // parent, so an empty arena has no other way to grow.
    if (!nodes_.empty()) return 0;

    ConstraintNode n;
    n.id = 0;
    n.parent = kNoConstraintNode;
    n.depth = 0;
    n.digest = constraint_digest(n.claims);
    nodes_.push_back(std::move(n));
    ++telemetry_.created;
    return 0;
}

const ConstraintNode& ConstraintArena::get(ConstraintNodeId id) const {
    if (id < 0 || static_cast<std::size_t>(id) >= nodes_.size()) {
        throw std::out_of_range("lllg: unknown ConstraintNodeId");
    }
    return nodes_[static_cast<std::size_t>(id)];
}

bool ConstraintArena::duplicate_rejected_(const ConstraintNode& parent, int robot, int cell) {
    for (const ForcedClaim& c : parent.claims) {
        // depth == the number of robots constrained. A robot named twice would break
        // that invariant, and the second claim would silently overrule the first.
        if (c.robot == robot) {
            ++telemetry_.rejected;
            ++telemetry_.rejected_duplicate_robot;
            return true;
        }
    }
    for (const ForcedClaim& c : parent.claims) {
        // Two robots pinned to one cell is a vertex conflict the certificate would veto
        // anyway; asking for it wastes the branch.
        if (c.cell == cell) {
            ++telemetry_.rejected;
            ++telemetry_.rejected_duplicate_cell;
            return true;
        }
    }
    return false;
}

ConstraintNodeId ConstraintArena::append_(const ConstraintNode& parent, int robot, int cell) {
    ConstraintNode n;
    n.id = static_cast<ConstraintNodeId>(nodes_.size());
    n.parent = parent.id;
    n.claims = parent.claims;  // the parent is COPIED, never extended in place
    n.claims.push_back(ForcedClaim{robot, cell});
    n.depth = static_cast<int>(n.claims.size());
    n.digest = constraint_digest(n.claims);

    const ConstraintNodeId id = n.id;
    nodes_.push_back(std::move(n));
    ++telemetry_.created;
    return id;
}

ConstraintNodeId ConstraintArena::child(ConstraintNodeId parent, int robot, int cell) {
    const ConstraintNode& p = get(parent);  // an unknown parent id is a BUG: it throws
    if (robot < 0 || cell < 0) {
        ++telemetry_.rejected;
        ++telemetry_.rejected_bad_index;
        return kNoConstraintNode;
    }
    if (duplicate_rejected_(p, robot, cell)) return kNoConstraintNode;
    return append_(p, robot, cell);
}

ConstraintNodeId ConstraintArena::child(ConstraintNodeId parent, int robot, int cell,
                                        const GridView& grid,
                                        const std::vector<RobotState>& states) {
    const ConstraintNode& p = get(parent);

    const bool bad_robot = robot < 0 || static_cast<std::size_t>(robot) >= states.size();
    const bool bad_cell =
        grid.map == nullptr || cell < 0 || cell >= grid.rows * grid.cols;
    if (bad_robot || bad_cell) {
        ++telemetry_.rejected;
        ++telemetry_.rejected_bad_index;
        return kNoConstraintNode;
    }
    if (duplicate_rejected_(p, robot, cell)) return kNoConstraintNode;

    // A wall, a non-adjacent cell, a committed robot. NOT convertible into a wait: a
    // search handed a W where it asked for a move records a branch it never explored.
    if (!valid_forced_claim(grid, states, robot, cell)) {
        ++telemetry_.rejected;
        ++telemetry_.rejected_infeasible;
        return kNoConstraintNode;
    }
    return append_(p, robot, cell);
}

std::vector<ConstraintNodeId> ConstraintArena::expand(ConstraintNodeId parent, int robot,
                                                      const std::vector<int>& ranked_candidates,
                                                      const GridView& grid,
                                                      const std::vector<RobotState>& states) {
    (void)get(parent);  // throw on a bad id BEFORE anything is counted against the search
    ++telemetry_.expansions;

    std::vector<ConstraintNodeId> children;
    children.reserve(ranked_candidates.size());

    // Siblings are ALTERNATIVES. A candidate cell this expansion already emitted is the
    // same branch again, so it is refused here rather than searched twice.
    std::vector<int> emitted;
    emitted.reserve(ranked_candidates.size());

    for (const int cell : ranked_candidates) {
        if (std::find(emitted.begin(), emitted.end(), cell) != emitted.end()) {
            ++telemetry_.rejected;
            ++telemetry_.rejected_duplicate_cell;
            continue;
        }
        const ConstraintNodeId id = child(parent, robot, cell, grid, states);
        if (id == kNoConstraintNode) continue;
        emitted.push_back(cell);
        children.push_back(id);
    }
    return children;
}

std::vector<int> ConstraintArena::forced_cells(ConstraintNodeId id, int robot_count) const {
    const ConstraintNode& n = get(id);
    if (robot_count < 0) {
        throw std::invalid_argument("lllg: forced_cells robot_count must be non-negative");
    }
    for (const ForcedClaim& c : n.claims) {
        // Truncating would DROP a constraint, and the search would then believe it
        // forced a robot it did not force. Refuse instead.
        if (c.robot >= robot_count) {
            throw std::invalid_argument("lllg: forced_cells robot_count cannot carry the claims");
        }
    }

    std::vector<int> forced(static_cast<std::size_t>(robot_count), -1);
    for (const ForcedClaim& c : n.claims) {
        forced[static_cast<std::size_t>(c.robot)] = c.cell;
    }
    return forced;
}

}  // namespace atlas
