// P4 RED (tree half) -- the LAZY LOW-LEVEL CONSTRAINT TREE of the windowed LaCAM port.
// Framework-FREE: stdlib + atlas headers only.
//
// WHAT THIS PINS, AND WHY EACH ONE IS A DEFECT WE HAVE ALREADY PAID FOR.
//
//  1. LAZINESS. The reference expands ONE robot per low-level node (lacam.cpp: the
//     robot at order[L->depth]) and pushes one child per candidate cell. The joint
//     Cartesian product of a 4-robot fixture is 5^4 = 625 successors; the lazy tree
//     must create O(candidates) nodes for a root-to-leaf branch. A tree that quietly
//     enumerated the product would not be wrong, it would be a search that never
//     returns inside the window -- which is indistinguishable from "the mechanism does
//     nothing", the exact failure this port is trying not to repeat.
//
//  2. AN IMPOSSIBLE CONSTRAINT IS REJECTED AND COUNTED, NEVER A SILENT W. A search that
//     asks for a move and is handed a wait it cannot tell apart from a move LEARNS A
//     LIE: it will believe it explored a branch it never explored. So a claim into a
//     wall / a non-adjacent cell / a committed robot / a cell another robot in the same
//     node already holds does not create a node at all, and the refusal is a counter.
//
//  3. IMMUTABILITY. Nodes are values in an append-only arena addressed by integer id.
//     Creating a child may not touch its parent -- not its claims, not its depth, not
//     its digest -- and a reference handed out before the child existed must still be
//     the same node afterwards. (That is why the arena is a deque, not a vector: a
//     vector's reallocation would invalidate every reference the search holds.)
//
//  4. ONE STABLE IDENTITY PER CONTENT. The digest is canonicalized by robot id, so the
//     same set of forced claims reached along two different orders is ONE identity.
#include <cstdio>
#include <stdexcept>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "geom/box_motion.h"
#include "joint/lllg/constraint_tree.h"

namespace {

using atlas::Act;
using atlas::ConstraintArena;
using atlas::ConstraintNode;
using atlas::ConstraintNodeId;
using atlas::ForcedClaim;
using atlas::GridView;
using atlas::RobotState;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_constraint_tree: FAIL: %s\n", what);
    }
}

// A 5x5 map with two walls: cell 7 (row 1, col 2) and cell 12 (row 2, col 2).
//
//     .  .  .  .  .        0  1  2  3  4
//     .  .  #  .  .        5  6  7  8  9
//     .  .  #  .  .       10 11 12 13 14
//     .  .  .  .  .       15 16 17 18 19
//     .  .  .  .  .       20 21 22 23 24
constexpr int kRows = 5;
constexpr int kCols = 5;

std::vector<int> wall_map() {
    std::vector<int> m(static_cast<std::size_t>(kRows * kCols), 0);
    m[7] = 1;
    m[12] = 1;
    return m;
}

// d = 3 is the competition action duration; a robot at a boundary has counter_count 0
// and current_action NA, which is what makes it re-decidable (RobotState::is_committed).
RobotState rb(int id, int cell, int ori) {
    return RobotState(id, cell, ori, Act::NA, 0, 3, 0, 0, false, 0);
}

// A COMMITTED robot: it has already begun an action and the tube model will carry it to
// completion. No low-level constraint may overrule it (plan section 3, invariant 1).
RobotState committed(int id, int cell, int ori, Act a) {
    return RobotState(id, cell, ori, a, 1, 3, 0, 0, false, 0);
}

// Four robots in the open, none committed.
//   r0 at 6  (neighbours 5, 11, 1; 7 is a WALL)
//   r1 at 8  (neighbours 3, 7(wall), 9, 13)
//   r2 at 16 (neighbours 11, 15, 17, 21)
//   r3 at 18 (neighbours 13, 17, 19, 23)
std::vector<RobotState> fleet4() {
    return {rb(0, 6, atlas::kEast), rb(1, 8, atlas::kSouth), rb(2, 16, atlas::kNorth),
            rb(3, 18, atlas::kWest)};
}

// -------------------------------------------------------------------------------

void root_constrains_nobody() {
    ConstraintArena arena;
    const ConstraintNodeId r = arena.root();

    const ConstraintNode& n = arena.get(r);
    check(n.depth == 0, "the root has depth 0");
    check(n.claims.empty(), "the root forces no robot");
    check(n.parent == atlas::kNoConstraintNode, "the root has no parent");
    check(arena.size() == 1, "the root is one node");

    const std::vector<int> forced = arena.forced_cells(r, 4);
    check(forced.size() == 4, "forced_cells covers the fleet");
    bool all_free = true;
    for (int c : forced) {
        if (c != -1) all_free = false;
    }
    check(all_free, "every robot is FREE under the root constraint");

    // Every high-level node's low-level tree starts from the same "constrain nobody"
    // node, so root() is idempotent rather than a second empty node per high-level node.
    check(arena.root() == r, "root() is idempotent");
    check(arena.size() == 1, "a second root() appends nothing");
}

void a_child_constrains_exactly_one_more_robot() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};
    const std::vector<RobotState> states = fleet4();

    ConstraintArena arena;
    const ConstraintNodeId r = arena.root();
    const ConstraintNodeId c1 = arena.child(r, 0, 5, grid, states);
    check(c1 != atlas::kNoConstraintNode, "a legal forced claim creates a child");
    check(arena.get(c1).depth == 1, "a child constrains exactly one more robot");
    check(arena.get(c1).claims.size() == 1, "depth == the number of forced claims");
    check(arena.get(c1).parent == r, "the child points back at its parent");

    const ConstraintNodeId c2 = arena.child(c1, 1, 9, grid, states);
    check(arena.get(c2).depth == 2, "a grandchild constrains two robots");
    check(arena.get(c2).claims.size() == 2, "the claim vector grows by exactly one");
    check(arena.get(c2).claims[0] == ForcedClaim{0, 5}, "the parent's claim is kept, in order");
    check(arena.get(c2).claims[1] == ForcedClaim{1, 9}, "the new claim is appended last");

    const std::vector<int> forced = arena.forced_cells(c2, 4);
    check(forced[0] == 5 && forced[1] == 9, "forced_cells reports both constrained robots");
    check(forced[2] == -1 && forced[3] == -1, "unconstrained robots stay FREE (-1)");
}

// A robot's candidate list is its OWN cell plus its non-wall 4-neighbours: at most 5.
// Expanding a full root-to-leaf branch of a 4-robot fixture must therefore create at
// most 4 * 5 = 20 nodes on top of the root -- never the 5^4 = 625 joint successors.
void sibling_generation_is_lazy_not_cartesian() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};
    const std::vector<RobotState> states = fleet4();

    // What the ClaimWitness of the successor would report, in RANKED order. Every cell
    // here is legal for its robot; the tree's job is to make one child per candidate.
    const std::vector<std::vector<int>> candidates = {
        {5, 11, 1, 6},       // r0 (7 is a wall, so it is not a candidate)
        {13, 9, 3, 8},       // r1
        {17, 11, 21, 15, 16},  // r2
        {17, 13, 19, 23, 18},  // r3
    };
    const std::vector<int> order = {0, 1, 2, 3};  // the search's deterministic robot order

    ConstraintArena arena;
    ConstraintNodeId node = arena.root();
    long long expected = 1;
    for (int depth = 0; depth < 4; ++depth) {
        const int robot = order[static_cast<std::size_t>(depth)];
        const std::vector<ConstraintNodeId> kids =
            arena.expand(node, robot, candidates[static_cast<std::size_t>(robot)], grid, states);
        check(!kids.empty(), "expanding a node yields at least one sibling");
        // At depth d the ancestor chain already holds d cells, so a candidate may be
        // refused as a duplicate cell -- but never MORE children than candidates.
        check(kids.size() <= candidates[static_cast<std::size_t>(robot)].size(),
              "one child per candidate cell at most");
        expected += static_cast<long long>(kids.size());
        // Descend the first (best-ranked) sibling, as the FIFO low-level queue does.
        node = kids[0];
    }

    check(static_cast<long long>(arena.size()) == expected,
          "the arena holds exactly root + the children it reported");
    check(arena.size() <= 21, "a root-to-leaf branch is O(candidates), not O(product)");
    check(arena.size() < 625, "the joint Cartesian product (5^4) was never enumerated");
    check(arena.get(node).depth == 4, "the branch reached depth 4 (one robot per level)");

    // The "constrain nobody" root is SHARED by every high-level node's low-level tree,
    // and each of those trees expands it with its OWN deterministic first robot. So a
    // second expansion of the root is legal and APPENDS -- it is not a duplicate, and
    // the growth is still additive in candidates, never multiplicative.
    const std::size_t before = arena.size();
    const std::vector<ConstraintNodeId> other =
        arena.expand(arena.root(), 1, candidates[1], grid, states);
    check(arena.size() == before + other.size(),
          "a second high-level node may expand the shared root, additively");
}

void impossible_constraints_are_rejected_and_counted() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};
    std::vector<RobotState> states = fleet4();
    states.push_back(committed(4, 21, atlas::kNorth, Act::FW));  // mid-action robot

    ConstraintArena arena;
    const ConstraintNodeId r = arena.root();
    const std::size_t base = arena.size();

    // (a) a WALL. Cell 7 is adjacent to r0's cell 6, and it is a wall.
    check(arena.child(r, 0, 7, grid, states) == atlas::kNoConstraintNode,
          "a forced claim into a wall is rejected");
    // (b) NOT ADJACENT. Cell 0 is two steps from cell 6.
    check(arena.child(r, 0, 0, grid, states) == atlas::kNoConstraintNode,
          "a non-adjacent forced claim is rejected");
    // (c) A COMMITTED robot cannot be re-decided by any constraint.
    check(arena.child(r, 4, 16, grid, states) == atlas::kNoConstraintNode,
          "a forced claim on a committed robot is rejected");
    // (d) OUT OF RANGE robot and cell.
    check(arena.child(r, 9, 5, grid, states) == atlas::kNoConstraintNode,
          "a forced claim on a robot that does not exist is rejected");
    check(arena.child(r, 0, 999, grid, states) == atlas::kNoConstraintNode,
          "a forced claim on a cell that does not exist is rejected");
    check(arena.child(r, -1, 5, grid, states) == atlas::kNoConstraintNode,
          "a negative robot index is rejected");

    check(arena.size() == base, "a rejected constraint appends NO node");
    check(arena.telemetry().rejected == 6, "every refusal is counted");
    check(arena.telemetry().rejected_infeasible == 3, "wall / non-adjacent / committed are typed");
    check(arena.telemetry().rejected_bad_index == 3, "out-of-range robot and cell are typed");

    // (e) DUPLICATE CELL inside one node: two robots cannot occupy cell 11 together.
    const ConstraintNodeId c1 = arena.child(r, 0, 11, grid, states);
    check(c1 != atlas::kNoConstraintNode, "r0 -> 11 is legal on its own");
    check(arena.child(c1, 2, 11, grid, states) == atlas::kNoConstraintNode,
          "a second robot forced onto the same cell is rejected");
    check(arena.telemetry().rejected_duplicate_cell == 1, "the duplicate cell is typed");

    // (f) DUPLICATE ROBOT: depth must equal the number of robots constrained.
    check(arena.child(c1, 0, 5, grid, states) == atlas::kNoConstraintNode,
          "constraining the same robot twice is rejected");
    check(arena.telemetry().rejected_duplicate_robot == 1, "the duplicate robot is typed");

    const auto& tel = arena.telemetry();
    check(tel.rejected == tel.rejected_bad_index + tel.rejected_duplicate_robot +
                              tel.rejected_duplicate_cell + tel.rejected_infeasible,
          "the rejection classes close on the total (no unclassified refusal)");
}

// The load-bearing half of (2): a refused claim must not be laundered into a HOLD.
void a_rejected_claim_never_becomes_a_silent_wait() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};
    const std::vector<RobotState> states = fleet4();

    ConstraintArena arena;
    const ConstraintNodeId r = arena.root();

    // A candidate list that contains NOTHING legal for r0 -- a wall and a far cell.
    // The tree must produce zero children, not one child that quietly holds cell 6.
    const std::vector<ConstraintNodeId> kids = arena.expand(r, 0, {7, 0}, grid, states);
    check(kids.empty(), "an all-illegal candidate list creates no child");
    check(arena.size() == 1, "and appends nothing to the arena");
    check(arena.telemetry().rejected == 2, "both illegal candidates are counted");

    // A mixed list keeps only the legal ones, in ranked order, and the illegal ones do
    // not reappear as a hold on the robot's own cell.
    const std::vector<ConstraintNodeId> kids2 = arena.expand(r, 0, {7, 5, 0, 11}, grid, states);
    check(kids2.size() == 2, "only the legal candidates become children");
    check(arena.get(kids2[0]).claims[0] == ForcedClaim{0, 5}, "ranked order is preserved");
    check(arena.get(kids2[1]).claims[0] == ForcedClaim{0, 11}, "and the second ranked cell follows");
    for (ConstraintNodeId k : kids2) {
        check(arena.get(k).claims[0].cell != 6, "no child forces the robot to hold its own cell");
    }
}

// A sibling is an ALTERNATIVE. Two siblings pinning the same robot to the same cell are
// the same branch searched twice -- work the window does not have, and a node budget
// spent on nothing.
void a_repeated_candidate_is_not_a_second_alternative() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};
    const std::vector<RobotState> states = fleet4();

    ConstraintArena arena;
    const ConstraintNodeId r = arena.root();
    const std::vector<ConstraintNodeId> kids = arena.expand(r, 0, {5, 5, 11}, grid, states);
    check(kids.size() == 2, "a repeated candidate cell yields no second sibling");
    check(arena.telemetry().rejected_duplicate_cell == 1, "the repeat is counted as a duplicate cell");
    check(arena.size() == 3, "root + two distinct alternatives");
}

void repeated_content_has_one_stable_identity() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};
    const std::vector<RobotState> states = fleet4();

    ConstraintArena arena;
    const ConstraintNodeId r = arena.root();

    // Path A: constrain r0 then r2. Path B: constrain r2 then r0. Same CONTENT.
    const ConstraintNodeId a = arena.child(arena.child(r, 0, 5, grid, states), 2, 17, grid, states);
    const ConstraintNodeId b = arena.child(arena.child(r, 2, 17, grid, states), 0, 5, grid, states);
    check(a != b, "two different nodes were created");
    check(arena.get(a).digest == arena.get(b).digest,
          "the same forced-claim CONTENT has one identity whatever order built it");

    // Different content must not collide.
    const ConstraintNodeId c = arena.child(arena.child(r, 0, 11, grid, states), 2, 17, grid, states);
    check(arena.get(c).digest != arena.get(a).digest, "a different cell is a different identity");
    check(arena.get(r).digest != arena.get(a).digest, "the root is not a constrained node");

    // The digest is a pure function of content, computable without the arena.
    const std::vector<ForcedClaim> content = {ForcedClaim{2, 17}, ForcedClaim{0, 5}};
    check(atlas::constraint_digest(content) == arena.get(a).digest,
          "constraint_digest() reproduces a node's identity from its claims alone");

    // Two arenas agree: no address, allocation order, or counter can reach the digest.
    ConstraintArena other;
    const ConstraintNodeId a2 =
        other.child(other.child(other.root(), 0, 5, grid, states), 2, 17, grid, states);
    check(other.get(a2).digest == arena.get(a).digest, "the identity is stable across arenas");
}

void a_parent_is_bit_identical_before_and_after_a_child() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};
    const std::vector<RobotState> states = fleet4();

    ConstraintArena arena;
    const ConstraintNodeId r = arena.root();
    const ConstraintNodeId p = arena.child(r, 0, 5, grid, states);

    const ConstraintNode before = arena.get(p);       // a VALUE copy
    const ConstraintNode& live = arena.get(p);        // a reference held across appends

    for (int cell : {13, 9, 3, 8}) {
        arena.child(p, 1, cell, grid, states);
    }
    arena.expand(p, 2, {17, 11, 21, 15, 16}, grid, states);

    check(arena.get(p) == before, "creating children leaves the parent bit-identical");
    check(live == before, "a reference taken before the appends still names the same node");
    check(arena.get(p).claims.size() == 1, "the parent did not absorb its children's claims");
    check(arena.get(p).depth == 1, "the parent's depth is unchanged");
    check(arena.get(r).claims.empty(), "the root is still the empty constraint");
}

void forced_cells_round_trips() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};
    const std::vector<RobotState> states = fleet4();

    ConstraintArena arena;
    ConstraintNodeId n = arena.root();
    n = arena.child(n, 3, 19, grid, states);
    n = arena.child(n, 0, 11, grid, states);
    n = arena.child(n, 1, 13, grid, states);

    const std::vector<int> forced = arena.forced_cells(n, 4);
    check(forced.size() == 4, "forced_cells is fleet-sized");
    check(forced[0] == 11, "r0's forced cell round-trips");
    check(forced[1] == 13, "r1's forced cell round-trips");
    check(forced[2] == -1, "the unconstrained robot is -1, not 0");
    check(forced[3] == 19, "r3's forced cell round-trips");

    // A fleet-size that cannot hold every claim would DROP a constraint, and the search
    // would then believe it forced a robot it did not force. Refuse, never truncate.
    bool threw = false;
    try {
        (void)arena.forced_cells(n, 2);
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    check(threw, "a robot_count too small to carry the claims is REFUSED, not truncated");
}

void valid_forced_claim_matches_the_pibt_candidate_set() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};

    // r0 at cell 6; r1 at cell 5 (column 0) to pin the row-WRAP case; r2 committed.
    const std::vector<RobotState> states = {rb(0, 6, atlas::kEast), rb(1, 5, atlas::kEast),
                                            committed(2, 20, atlas::kNorth, Act::CR)};

    check(atlas::valid_forced_claim(grid, states, 0, 6), "a robot may be forced to HOLD its cell");
    check(atlas::valid_forced_claim(grid, states, 0, 5), "a free west neighbour is claimable");
    check(atlas::valid_forced_claim(grid, states, 0, 1), "a free north neighbour is claimable");
    check(atlas::valid_forced_claim(grid, states, 0, 11), "a free south neighbour is claimable");
    check(!atlas::valid_forced_claim(grid, states, 0, 7), "the east neighbour is a WALL");
    check(!atlas::valid_forced_claim(grid, states, 0, 12), "a wall two steps away is not claimable");
    check(!atlas::valid_forced_claim(grid, states, 0, 0), "a non-adjacent free cell is not claimable");

    // Cell 4 is 5 - 1, but it is on the PREVIOUS ROW: a flat index difference of 1 is
    // not adjacency. This is exactly the bug that would let a robot teleport across the
    // map edge, and the PIBT candidate generator guards it with a column test.
    check(!atlas::valid_forced_claim(grid, states, 1, 4), "an index-adjacent cell that WRAPS a row is not claimable");
    check(atlas::valid_forced_claim(grid, states, 1, 6), "the real east neighbour still is");

    check(!atlas::valid_forced_claim(grid, states, 2, 15), "a COMMITTED robot cannot be forced");
    check(!atlas::valid_forced_claim(grid, states, 2, 20), "not even to hold: it is not re-decidable");

    check(!atlas::valid_forced_claim(grid, states, 3, 6), "a robot index past the fleet is refused");
    check(!atlas::valid_forced_claim(grid, states, 0, -1), "a negative cell is refused");
    check(!atlas::valid_forced_claim(grid, states, 0, 25), "a cell past the map is refused");
}

void an_unknown_parent_id_is_a_programming_error() {
    const std::vector<int> map = wall_map();
    const GridView grid{kRows, kCols, &map};
    const std::vector<RobotState> states = fleet4();

    ConstraintArena arena;
    (void)arena.root();

    // A bad robot or cell is DATA (the witness said so): reject and count. A bad node id
    // is a BUG in the search loop: it must not be silently swallowed into a counter.
    bool threw = false;
    try {
        (void)arena.child(77, 0, 5, grid, states);
    } catch (const std::out_of_range&) {
        threw = true;
    }
    check(threw, "an unknown parent id throws rather than fabricating a node");

    threw = false;
    try {
        (void)arena.get(77);
    } catch (const std::out_of_range&) {
        threw = true;
    }
    check(threw, "get() on an unknown id throws");
}

}  // namespace

int main() {
    root_constrains_nobody();
    a_child_constrains_exactly_one_more_robot();
    sibling_generation_is_lazy_not_cartesian();
    impossible_constraints_are_rejected_and_counted();
    a_rejected_claim_never_becomes_a_silent_wait();
    a_repeated_candidate_is_not_a_second_alternative();
    repeated_content_has_one_stable_identity();
    a_parent_is_bit_identical_before_and_after_a_child();
    forced_cells_round_trips();
    valid_forced_claim_matches_the_pibt_candidate_set();
    an_unknown_parent_id_is_a_programming_error();

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_constraint_tree: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("lllg_constraint_tree: OK (%d checks)\n", g_checks);
    return 0;
}
