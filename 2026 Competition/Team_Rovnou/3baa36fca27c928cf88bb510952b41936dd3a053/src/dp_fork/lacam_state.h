#pragma once
// ============================================================================
// src/dp_fork/lacam_state.h -- (location, orientation) State for the
// LaCAM(loc,ori) configuration-space search core.
//
// LoRR agents have a heading: an action is one of {forward, rotate-CW,
// rotate-CCW, wait}, and a rotation costs a whole timestep. The canonical
// academic LaCAM (Okumura, AAAI-23) searches over orientation-FREE configs and
// pays for rotation only as a post-hoc realizer -- which makes the search blind
// to turn cost on exactly the dense/door maps where it must win. We therefore
// make the search State NATIVELY (loc,ori): the systematic config-space search
// (the backtracking primitive PIBT/EPIBT lack) prices rotation IN-search.
//
// Orientation convention matches the framework / orient_h.h:
//   0=East, 1=South, 2=West, 3=North ; cell move offsets {+1,+cols,-1,-cols} ;
//   CR (clockwise)        = (ori + 1) & 3   (E->S->W->N)
//   CCR (counter-clockwise)= (ori + 3) & 3
// Header-only, framework-independent (no SharedEnvironment) so it is unit-test-
// and arena-testable in isolation, per the layer-bench doctrine.
// ============================================================================

#include <cstdint>
#include <vector>

namespace DPFork {
namespace Lacam {

// The four per-timestep actions, in the framework's encoding order.
enum Action : uint8_t {
    FW = 0,   // move forward one cell in the current orientation
    CR = 1,   // rotate clockwise in place (ori -> (ori+1)&3)
    CCR = 2,  // rotate counter-clockwise in place (ori -> (ori+3)&3)
    W = 3,    // wait in place
};

// A single agent's search state: a grid cell and a heading.
// loc is a flat cell index (row*cols + col); loc == -1 marks "unassigned"
// (used while a successor configuration is being filled in).
struct State {
    int loc = -1;
    int ori = 0;
};

inline bool operator==(const State& a, const State& b) {
    return a.loc == b.loc && a.ori == b.ori;
}
inline bool operator!=(const State& a, const State& b) { return !(a == b); }

// A dense, order-preserving key for hashing / dedup: loc*4 + ori.
// (Distinct (loc,ori) pairs map to distinct keys; orientation is the low 2 bits.)
inline long long state_key(const State& s) {
    return static_cast<long long>(s.loc) * 4 + s.ori;
}

// A joint configuration: one State per agent, indexed by agent id.
using Config = std::vector<State>;

// Clockwise / counter-clockwise rotation of a heading.
inline int rotate_cw(int ori) { return (ori + 1) & 3; }
inline int rotate_ccw(int ori) { return (ori + 3) & 3; }

// The single per-timestep Action that takes `from` to the adjacent state `to`.
// Assumes `to` is a legal one-step successor of `from` (a forward move keeps the
// heading and changes the cell; CR/CCR keep the cell and turn; otherwise wait).
inline Action action_of(const State& from, const State& to) {
    if (from.loc != to.loc) return FW;
    if (to.ori == rotate_cw(from.ori)) return CR;
    if (to.ori == rotate_ccw(from.ori)) return CCR;
    return W;
}

}  // namespace Lacam
}  // namespace DPFork
