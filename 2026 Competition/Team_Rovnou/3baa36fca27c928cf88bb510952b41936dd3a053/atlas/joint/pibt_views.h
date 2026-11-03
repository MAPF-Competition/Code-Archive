#pragma once
// The three OPTIONAL VALUE VIEWS through which an outer search drives the EXISTING
// atlas::pibt_step. Framework-FREE: standard library only.
//
// WHY A SEPARATE HEADER. joint/pibt.h includes this file, so this file may never
// include anything from joint/lllg/** -- that cycle would be fatal and it would also
// make Atlas's joint layer depend on a default-OFF mechanism. The direction is fixed:
// LLLG knows about PIBT; PIBT knows only about these three plain values.
//
// WHY VIEWS AND NOT A SECOND PIBT. The measured failure of the previous port attempt
// was a second, divergent PIBT implementation whose corridor behaviour was broken. So
// LaCAM does not get its own successor generator: it gets three narrow inputs to the
// one that already exists, keeps Atlas priority inheritance, push chains, move_check,
// oriented actions, and -- above all -- keeps atlas::certify as the ONLY safety
// authority. Guidance and forced claims choose CANDIDATES; they never certify one.
//
// WHY THE WITNESS CARRIES THE RANKED LIST. A LaCAM low-level constraint tree builds
// its next sibling from the alternatives the previous ranking CONSIDERED, not from the
// winner. A witness that reported only the claimed cell would force the tree to
// re-derive the candidate set from the map -- a second, drifting copy of the ranking
// rule. So the step reports what it ranked, in the order it ranked it, and the tree
// reads exactly that.
//
// ALL THREE ARE ABSENT BY DEFAULT. With every pointer null, pibt_step must produce
// byte-identical actions to today: no extra allocation, no extra branch that can
// reorder a candidate. That is the default-OFF contract, and it is a test, not a hope.
#include <vector>

namespace atlas {

// The LLLG guidance's first requested cell for each robot this action slot.
// preferred_cell[i] < 0 means "no guidance for robot i" -- that robot ranks exactly as
// it does today. A guidance cell is a PREFERENCE, so an infeasible one must fall
// through to the existing Atlas ranking rather than becoming a wait.
struct GuidedPreferenceView {
    const std::vector<int>* preferred_cell = nullptr;
};

// A LaCAM low-level constraint: robot i's next claim is FIXED to forced_cell[i].
// forced_cell[i] < 0 means "unconstrained" -- causalPIBT decides it, with priority
// inheritance, exactly as it does today. An INVALID forced claim (a wall, a
// non-adjacent cell, a duplicate, or an attempt to override a committed action) is
// REJECTED and counted; it is never silently converted into a W, because a wait that
// the search believes was a forced move is how a search learns a lie.
struct ForcedClaimView {
    const std::vector<int>* forced_cell = nullptr;
};

// What the step actually decided, and what it CONSIDERED. This is the ONLY input the
// LaCAM constraint tree uses to build sibling/child constraints.
struct ClaimWitness {
    // Per robot: the cell it claimed (>= 0). A robot that holds claims its own cell.
    std::vector<int> claimed;
    // Per robot: the candidate cells it ranked, in RANKED order. candidates[i][0] is
    // therefore the cell the ranking preferred, which is not necessarily claimed[i] --
    // a higher-priority robot may have taken it.
    std::vector<std::vector<int>> candidates;

    long long forced_honoured = 0;
    long long forced_rejected = 0;      // a forced claim the step refused as invalid
    long long guided_ranked_first = 0;  // rankings whose winner was the guidance cell
    long long guided_changed_order = 0; // rankings where guidance moved a candidate up
};

}  // namespace atlas
