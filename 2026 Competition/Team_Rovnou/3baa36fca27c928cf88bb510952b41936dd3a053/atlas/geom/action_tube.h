#pragma once
// The simulator's STATE physics, mirrored with zero framework dependency.
//
// ATLAS's bet is that the planner and the executor can reason over the exact
// geometry the official ActionModelWithRotate uses to advance a robot and to
// place its collision box. To keep that geometry reusable in cost-to-go fields,
// PIBT successors, and the executor -- none of which may drag in the framework's
// State/Grid/Counter -- this header re-derives the two primitives from scratch:
//
//   * result_state       -> next_state    (one-tick discrete state transition)
//   * get_real_locations -> real_position (sub-cell box origin)
//
// It carries no framework include on purpose; tube_parity_test pins it to the
// real simulator over the full state cross product so the copy cannot drift.
#include <cstdint>

#include "../core/action.h"
#include "../core/agent_size.h"
#include "box_motion.h"

namespace atlas {

// `Act` is the canonical Atlas action enum and lives in core/action.h (included
// above); it mirrors inc/common.h `enum Action {FW,CR,CCR,W,NA}` with identical
// integer codes so a framework Action round-trips through static_cast without a
// lookup table. This header intentionally does not redefine it -- there is
// exactly one numeric mirror of the action enum in the tree.

// Box origin in continuous grid coordinates: x grows east (columns), y grows
// south (rows). The box extends +size in each axis from (x,y).
struct RealPos {
    float x = 0.0f;
    float y = 0.0f;
};

// The fields of the simulator's State that the STATE physics reads or writes.
// counter_max is kept because real_position divides by it, and next_state must
// preserve it across a tick (Counter copies maxCount, tick() touches only count).
struct TubeState {
    int location = -1;
    int timestep = -1;
    int orientation = -1;  // 0:east 1:south 2:west 3:north
    int counter_count = 0;
    int counter_max = 0;
    Act current_action = Act::NA;
};

// Mirror of ActionModelWithRotate::get_real_locations for a single state.
//
// Only a forward action that is genuinely in progress (maxCount>0, count>0)
// offsets the box off its cell centre; a rotation stays in-cell, and the offset
// is count/maxCount of a cell along the facing. The arithmetic is written to
// match the simulator operation for operation so the floats are bit-identical.
inline RealPos real_position(int cell, int orientation, Act current_action,
                             int counter_count, int counter_max, int cols) {
    const int row = cell / cols;
    const int col = cell % cols;
    float x = static_cast<float>(col);
    float y = static_cast<float>(row);

    if (current_action == Act::FW && counter_max > 0 && counter_count > 0) {
        const float frac =
            static_cast<float>(counter_count) / static_cast<float>(counter_max);
        switch (orientation) {
            case 0: x += frac; break;  // east
            case 1: y += frac; break;  // south
            case 2: x -= frac; break;  // west
            case 3: y -= frac; break;  // north
            default: break;
        }
    }
    return RealPos{x, y};
}

// Same, from a whole state. The resolver needs this form on every agent.
inline RealPos real_position(const TubeState& s, int cols) {
    return real_position(s.location, s.orientation, s.current_action,
                         s.counter_count, s.counter_max, cols);
}

namespace detail {
// Mirror of Counter::tick(): advance the edge counter, and on reaching maxCount
// wrap to 0 and report completion (the tick on which the robot changes cell or
// facing). Returns false while still mid-action.
inline bool counter_tick(int& count, int max_count) {
    ++count;
    if (count >= max_count) {
        count = 0;
        return true;
    }
    return false;
}
}  // namespace detail

// Mirror of ActionModelWithRotate::result_state.
//
// cols is required because the forward move is prev.location + moves[orientation]
// and the move offsets {1,cols,-1,-cols} are a function of the grid width -- the
// simulator reads them off the model it belongs to; here the caller supplies it.
//
// The committed-action rule: once an action has started (count>0 and a real
// current_action), a W merely pauses it (timestep advances, nothing else) and
// any other command is ignored -- the in-progress action continues to finish.
inline TubeState next_state(const TubeState& prev, Act requested, int cols) {
    const int moves[4] = {1, cols, -1, -cols};

    TubeState next = prev;  // carries counter_max, delay-free fields, etc.
    next.timestep = prev.timestep + 1;
    int new_location = prev.location;
    int new_orientation = prev.orientation;

    Act executed = requested;
    if (prev.counter_count > 0 && prev.current_action != Act::NA) {
        if (requested == Act::W) return next;  // paused: prev + one timestep
        executed = prev.current_action;        // any other command is ignored
    }

    if (executed == Act::FW) {
        if (detail::counter_tick(next.counter_count, next.counter_max)) {
            new_location += moves[prev.orientation];
            next.current_action = Act::NA;
        } else {
            next.current_action = Act::FW;
        }
    } else if (executed == Act::CR) {
        if (detail::counter_tick(next.counter_count, next.counter_max)) {
            new_orientation = (prev.orientation + 1) % 4;
            next.current_action = Act::NA;
        } else {
            next.current_action = Act::CR;
        }
    } else if (executed == Act::CCR) {
        if (detail::counter_tick(next.counter_count, next.counter_max)) {
            // Bug-compatible with the simulator: it negates then patches -1 to 3
            // rather than using a non-negative modulo. Mirror the observed result.
            new_orientation = (prev.orientation - 1) % 4;
            if (new_orientation == -1) new_orientation = 3;
            next.current_action = Act::NA;
        } else {
            next.current_action = Act::CCR;
        }
    } else {
        // Fresh W/NA on a non-committed state: no in-progress action survives.
        next.current_action = (prev.counter_count > 0) ? prev.current_action : Act::NA;
    }

    next.location = new_location;
    next.orientation = new_orientation;
    return next;
}

// The BoxMotion the simulator would build for this tick: the swept segment from
// where the box is now to where it is after next_state, tagged with agent_size.
// `agent_size` is a required validated AgentSize (no silent 1.0 default); its
// raw float feeds the POD BoxMotion.size the geometry hot path compares.
inline BoxMotion tick_motion(const TubeState& prev, Act requested, int cols,
                             AgentSize agent_size) {
    const RealPos p0 = real_position(prev.location, prev.orientation,
                                     prev.current_action, prev.counter_count,
                                     prev.counter_max, cols);
    const TubeState next = next_state(prev, requested, cols);
    const RealPos p1 = real_position(next.location, next.orientation,
                                     next.current_action, next.counter_count,
                                     next.counter_max, cols);
    return BoxMotion{p0.x, p0.y, p1.x, p1.y, agent_size.value()};
}

}  // namespace atlas
