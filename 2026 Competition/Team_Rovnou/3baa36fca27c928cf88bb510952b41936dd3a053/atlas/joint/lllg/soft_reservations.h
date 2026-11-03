#pragma once
// The SOFT RESERVATION TABLE (plan section 5.5): what the guidance bank has already asked
// for, indexed by action slot. Framework-FREE: stdlib + atlas headers only.
//
// IT IS A VALUE, AND THAT IS THE WHOLE DESIGN. The reference keeps ONE mutable collision
// table and clears/re-enrolls a path every time it replans a robot. Two independent bugs
// live in that shape and this repo has shipped both before: a clear that misses an entry
// leaves a GHOST (the robot detours around the route it is abandoning), and an enroll that
// double-counts leaves a phantom wall. Here the table is rebuilt from the bank, so there is
// no state to fall out of sync -- `exclude_robot` is not an erase, it is a build that never
// wrote the robot down in the first place.
//
// IT ESTIMATES CONGESTION AND NOTHING ELSE. Atlas `certify` remains the only safety
// authority: swept boxes, action counters, exact simultaneous execution. A reservation here
// is a PRICE the guidance A* pays, never a permission it is granted.
//
// THE THREE LEDGERS, AND WHY THERE ARE THREE.
//
//   body      WHERE A ROBOT IS at the end of each action slot. Vertex conflicts, and the
//             two halves of an opposite-edge (head-on) swap, are read from this.
//
//   claim     WHICH CELL A ROTATION HAS SPOKEN FOR. Atlas PIBT derives the ACTION from the
//             CLAIMED CELL (pibt.cpp action_for): a robot turning toward a neighbour has
//             claimed that neighbour and nobody else may take it -- but the robot has NOT
//             entered it. Writing the claim into `body` would put the robot in two cells at
//             once, and the edge test would then report a head-on swap against anyone
//             leaving the cell it is still standing in. So the claim blocks ENTRY and never
//             fabricates a TRAVERSAL. That distinction is the difference between a
//             conservative price and a lie.
//
//   terminal  WHERE A ROBOT STOPS. A path that ends is a robot that parks, and it goes on
//             occupying its last cell for every slot after that. Without this ledger the
//             guidance routes straight through robots that have arrived.
#include <vector>

#include "types.h"  // GuidancePath, GuidanceStep

namespace atlas {

class SoftReservationTable {
public:
    // Build the table for slots [0, horizon] from the CURRENT bank.
    //
    // `exclude_robot >= 0` omits exactly that robot's reservations -- the view a robot
    // replans against, so it never prices itself. `cells` is rows*cols; a step naming a
    // cell outside it is DROPPED rather than trusted, because an out-of-range reservation
    // would silently blank a whole row of the grid instead of failing.
    static SoftReservationTable build(const std::vector<GuidancePath>& bank, int horizon,
                                      int cells, int exclude_robot = -1);

    // Vertex + opposite-edge multiplicity for the transition
    //   (from_cell at slot) -> (to_cell at slot + 1).
    // Terminal occupancy is NOT included: a caller that wants the full price of entering
    // `to_cell` adds terminal_collisions(slot, to_cell). Two functions, because a parked
    // robot and a moving one are different facts and a single number would hide which.
    int collisions(int action_slot, int from_cell, int to_cell) const;

    // Robots whose guidance path ENDED on `cell` strictly before slot+1 -- i.e. robots that
    // are parked there and will not move out of the way.
    int terminal_collisions(int action_slot, int cell) const;

    int horizon() const { return horizon_; }
    int cells() const { return cells_; }

private:
    // One reservation. Sorted by (cell, robot) inside a time slice, so a lookup is a binary
    // search over an integer key: no hash, no allocation order, no address can reach a
    // count. The fleet contributes at most one body entry per slot, so these arrays are
    // fleet-sized, NOT map-sized -- a map-sized structure rebuilt per window is a defect
    // this planner has shipped three times.
    struct Occ {
        int cell = -1;
        int robot = -1;
    };
    struct Term {
        int cell = -1;
        int last_slot = 0;  // the robot is parked here for every slot AFTER this one
        int robot = -1;
    };

    int count_at(const std::vector<Occ>& slice, int cell) const;
    bool holds(const std::vector<Occ>& slice, int cell, int robot) const;

    int horizon_ = 0;
    int cells_ = 0;
    std::vector<std::vector<Occ>> body_;   // [slot] -> resulting-cell occupancy
    std::vector<std::vector<Occ>> claim_;  // [slot] -> rotation claimed-cell occupancy
    std::vector<Term> terminal_;           // sorted by (cell, last_slot, robot)
};

}  // namespace atlas
