#pragma once
// atlas::lllg -- the LAZY LOW-LEVEL CONSTRAINT TREE of the windowed LaCAM port.
// Framework-FREE: standard library + atlas headers only.
//
// WHAT A CONSTRAINT NODE IS. One node is an IMMUTABLE ordered vector of forced claims
// -- (robot, cell) pairs -- plus its parent id and its depth, where depth is exactly
// the number of robots it constrains. The root constrains nobody. Robots that no claim
// names are decided by the existing Atlas causalPIBT, with priority inheritance and
// push chains, exactly as they are today; a constraint only PINS one robot's next
// claim. Atlas certify() remains the only safety authority: a forced claim chooses a
// candidate, it never certifies one.
//
// WHY LAZY IS THE WHOLE POINT (reference lacam.cpp, LNode). Expanding a node at depth d
// picks ONE robot -- the d-th of the search's deterministic robot order -- and creates
// ONE CHILD PER CANDIDATE CELL of that robot, read from the ClaimWitness the successor
// itself produced. The joint Cartesian product of a 4-robot fixture is 5^4 = 625
// successors and of a 400-robot fleet it is not a number anyone writes down. A tree
// that enumerated it would not be incorrect, it would simply never return inside the
// planning window -- which is indistinguishable, in the score, from a mechanism that
// does nothing. So the tree is a queue of promises, not a product.
//
// WHY THE CANDIDATES COME FROM THE WITNESS AND NOT FROM THE MAP. Re-deriving the
// candidate set here would be a SECOND copy of the PIBT ranking rule, free to drift
// from the first. The step reports what it ranked, in the order it ranked it, and this
// tree consumes exactly that (see joint/pibt_views.h).
//
// WHY AN INVALID CONSTRAINT IS A REFUSAL AND NEVER A WAIT. Handing the search a W in
// place of the move it asked for teaches it a lie: it will record a branch it never
// explored, and prune it forever. So an impossible claim -- a wall, a non-adjacent
// cell, a committed robot, a cell another robot in the same node already holds -- makes
// NO node at all, and the refusal is a typed counter.
//
// STORAGE. An append-only arena of values addressed by integer id; no raw owning
// pointers, no node ever modified after construction, and creating a child cannot touch
// its parent. The arena is a std::deque precisely so that a reference the search holds
// stays valid across appends -- a std::vector would reallocate it out from under the
// caller.
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

#include "../../core/robot_state.h"  // RobotState (is_committed, cell, orientation)
#include "../../geom/box_motion.h"   // GridView (map[c] == 1 is a WALL)

namespace atlas {

using ConstraintNodeId = int;
inline constexpr ConstraintNodeId kNoConstraintNode = -1;

// One robot's next claim, PINNED. `cell` is the robot's own cell (a hold, which in the
// oriented model may still be spent rotating) or one of its free 4-neighbours.
struct ForcedClaim {
    int robot = -1;
    int cell = -1;

    bool operator==(const ForcedClaim& o) const { return robot == o.robot && cell == o.cell; }
    bool operator!=(const ForcedClaim& o) const { return !(*this == o); }
};

struct ConstraintNode {
    ConstraintNodeId id = kNoConstraintNode;
    ConstraintNodeId parent = kNoConstraintNode;
    int depth = 0;  // == claims.size(): one robot enters the constraint set per level
    std::vector<ForcedClaim> claims;  // root-to-node, in creation order
    std::uint64_t digest = 0;         // CONTENT identity; see constraint_digest()

    bool operator==(const ConstraintNode& o) const {
        return id == o.id && parent == o.parent && depth == o.depth && digest == o.digest &&
               claims == o.claims;
    }
    bool operator!=(const ConstraintNode& o) const { return !(*this == o); }
};

// Plan section 9.1: low-level constraints created / expanded / rejected. The four
// rejection classes CLOSE on `rejected` -- there is no unclassified refusal, because a
// refusal nobody can name is how a tree that has silently stopped branching hides.
struct ConstraintTelemetry {
    long long created = 0;    // nodes appended, root included
    long long expansions = 0;  // expand() calls
    long long rejected = 0;    // == the four classes below, summed
    long long rejected_bad_index = 0;
    long long rejected_duplicate_robot = 0;
    long long rejected_duplicate_cell = 0;
    long long rejected_infeasible = 0;  // valid_forced_claim() said no
};

// Is this claim one the CONFIGURATION could actually execute? Validity is decided HERE,
// in the tree, and not inside pibt_step -- PIBT only defends itself. The admissible set
// is exactly the PIBT candidate set (joint/pibt.cpp StepSolver): the robot's own cell,
// or a free in-bounds 4-neighbour that does not wrap a row. A COMMITTED robot is not
// re-decidable at all: the tube model carries its started action to completion whatever
// any search asks, so a constraint on it would be a claim about a fact.
bool valid_forced_claim(const GridView& grid, const std::vector<RobotState>& states, int robot,
                        int cell);

// The CONTENT identity of a constraint, canonicalized by robot id: the same set of
// forced claims reached along two different orders is ONE identity, on any host, in any
// arena. FNV-1a over integers only (the discipline of lllg/types.h) -- no address, no
// allocation order, no wall-clock, no float can reach it.
//
// IT IS NOT A SEARCH KEY. Identical constraint CONTENT under a different configuration
// is a different successor, so the high-level search must dedupe on the configuration
// digest (lllg/config_key.h), never on this.
std::uint64_t constraint_digest(const std::vector<ForcedClaim>& claims);

class ConstraintArena {
   public:
    // The "constrain nobody" node. IDEMPOTENT: every high-level node's low-level tree
    // starts from this same node, so it is created once and shared, and re-expanding it
    // (with another high-level node's first robot) is legal and additive.
    ConstraintNodeId root();

    // STRUCTURAL validation only: non-negative indices, no robot constrained twice, no
    // cell claimed twice inside one node. It cannot see the map or the fleet, so it
    // cannot reject a wall. Every caller inside the search uses the checked overload or
    // expand() below; this one exists for callers that have already run
    // valid_forced_claim() themselves.
    //
    // Returns kNoConstraintNode on refusal (counted). THROWS std::out_of_range on an
    // unknown parent id: a bad robot or cell is DATA the witness handed us, but a bad
    // node id is a BUG in the search loop and must not be swallowed into a counter.
    ConstraintNodeId child(ConstraintNodeId parent, int robot, int cell);

    // Structural validation AND valid_forced_claim() against the configuration this
    // low-level tree belongs to.
    ConstraintNodeId child(ConstraintNodeId parent, int robot, int cell, const GridView& grid,
                           const std::vector<RobotState>& states);

    // THE API THE SUCCESSOR GENERATOR CALLS. One robot -- the d-th of the search's
    // deterministic robot order, where d == get(parent).depth -- and one child per
    // candidate cell, in the RANKED order the ClaimWitness reported. Returns the child
    // ids in that same order, so a FIFO low-level queue tries the best-ranked
    // alternative first (reference: std::queue<LNode*>). Illegal candidates are counted
    // and skipped; they never become a child, and never a hold.
    std::vector<ConstraintNodeId> expand(ConstraintNodeId parent, int robot,
                                         const std::vector<int>& ranked_candidates,
                                         const GridView& grid,
                                         const std::vector<RobotState>& states);

    // THROWS std::out_of_range on an unknown id.
    const ConstraintNode& get(ConstraintNodeId id) const;

    // The ForcedClaimView payload: forced[i] is robot i's pinned cell, or -1 when the
    // robot is FREE for causalPIBT to decide. THROWS std::invalid_argument when
    // robot_count cannot carry every claim -- truncating would drop a constraint and
    // leave the search believing it forced a robot it did not force.
    std::vector<int> forced_cells(ConstraintNodeId id, int robot_count) const;

    std::size_t size() const { return nodes_.size(); }
    const ConstraintTelemetry& telemetry() const { return telemetry_; }

   private:
    // Both overloads share these, so the rejection classes cannot drift apart.
    bool duplicate_rejected_(const ConstraintNode& parent, int robot, int cell);
    ConstraintNodeId append_(const ConstraintNode& parent, int robot, int cell);

    // A deque, not a vector: references handed to the search survive later appends.
    std::deque<ConstraintNode> nodes_;
    ConstraintTelemetry telemetry_;
};

}  // namespace atlas
