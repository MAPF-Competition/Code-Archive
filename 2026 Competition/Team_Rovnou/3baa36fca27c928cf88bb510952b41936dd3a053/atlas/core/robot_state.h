#pragma once
// RobotState and its derived boundary / frozen-prefix views (PLANNER_FOUNDATION
// section 2.1). RobotState is the published planning/execution state for one
// robot; it is immutable after construction (accessors only, no setters) and
// projects losslessly onto the framework-free physics mirror geom/action_tube.h
// so the same fields drive route search, joint feasibility, and the executor.
#include <optional>

#include "action.h"
#include "../geom/action_tube.h"

namespace atlas {

// The (cell, orientation) a robot occupies at an action boundary. Route search
// plans over these. It is *extracted* from a RobotState only when the robot is
// at a boundary (counter_count == 0 && current_action == NA); see
// RobotState::boundary_state.
class BoundaryState {
public:
    BoundaryState(int cell, int orientation)
        : cell_(cell), orientation_(orientation) {}

    int cell() const { return cell_; }
    int orientation() const { return orientation_; }

private:
    int cell_;
    int orientation_;
};

class RobotState;  // forward-declared so FrozenPrefix can befriend it

// A committed motion action plus how many successful ticks remain before it
// completes (counter_max - counter_count). It can ONLY be minted by RobotState,
// so its action is always exactly the robot's committed current_action: a caller
// cannot fabricate a FrozenPrefix that disagrees with the robot. This is
// enforced by the type (private constructor + friend), not by a comment.
class FrozenPrefix {
public:
    Act action() const { return action_; }
    int remaining_ticks() const { return remaining_ticks_; }

private:
    friend class RobotState;
    FrozenPrefix(Act action, int remaining_ticks)
        : action_(action), remaining_ticks_(remaining_ticks) {}
    Act action_;
    int remaining_ticks_;
};

class RobotState {
public:
    RobotState(int robot_id, int cell, int orientation, Act current_action,
               int counter_count, int counter_max, int delay_min, int delay_max,
               bool in_delay, int simulation_tick)
        : robot_id_(robot_id),
          cell_(cell),
          orientation_(orientation),
          current_action_(current_action),
          counter_count_(counter_count),
          counter_max_(counter_max),
          delay_min_(delay_min),
          delay_max_(delay_max),
          in_delay_(in_delay),
          simulation_tick_(simulation_tick) {}

    int robot_id() const { return robot_id_; }
    int cell() const { return cell_; }
    int orientation() const { return orientation_; }
    Act current_action() const { return current_action_; }
    int counter_count() const { return counter_count_; }
    int counter_max() const { return counter_max_; }
    int delay_min() const { return delay_min_; }
    int delay_max() const { return delay_max_; }
    bool in_delay() const { return in_delay_; }
    int simulation_tick() const { return simulation_tick_; }

    // Committed == the counter has started on a real motion action. Only then is
    // there a frozen prefix the planner must preserve; otherwise the robot is
    // free to be routed from its boundary state.
    bool is_committed() const {
        return counter_count_ != 0 && current_action_ != Act::NA;
    }

    // The boundary view, present only at an action boundary.
    std::optional<BoundaryState> boundary_state() const {
        if (counter_count_ == 0 && current_action_ == Act::NA) {
            return BoundaryState(cell_, orientation_);
        }
        return std::nullopt;
    }

    // The committed-action view, present only while an action is in progress.
    std::optional<FrozenPrefix> frozen_prefix() const {
        if (!is_committed()) return std::nullopt;
        return FrozenPrefix(current_action_, counter_max_ - counter_count_);
    }

    // Lossless projection onto the physics mirror. TubeState carries every field
    // the geometry/resolver read; robot_id and the delay window are RobotState-
    // only and are supplied again to reconstruct (see from_tube_state).
    TubeState to_tube_state() const {
        TubeState s;
        s.location = cell_;
        s.timestep = simulation_tick_;
        s.orientation = orientation_;
        s.counter_count = counter_count_;
        s.counter_max = counter_max_;
        s.current_action = current_action_;
        return s;
    }

    // Reconstruct from a TubeState plus the RobotState-only fields. Round-trips
    // exactly: from_tube_state(r.to_tube_state(), r.robot_id(), r.delay_min(),
    // r.delay_max(), r.in_delay()) == r.
    static RobotState from_tube_state(const TubeState& s, int robot_id,
                                      int delay_min, int delay_max,
                                      bool in_delay) {
        return RobotState(robot_id, s.location, s.orientation, s.current_action,
                          s.counter_count, s.counter_max, delay_min, delay_max,
                          in_delay, s.timestep);
    }

    bool operator==(const RobotState& o) const {
        return robot_id_ == o.robot_id_ && cell_ == o.cell_ &&
               orientation_ == o.orientation_ &&
               current_action_ == o.current_action_ &&
               counter_count_ == o.counter_count_ &&
               counter_max_ == o.counter_max_ && delay_min_ == o.delay_min_ &&
               delay_max_ == o.delay_max_ && in_delay_ == o.in_delay_ &&
               simulation_tick_ == o.simulation_tick_;
    }
    bool operator!=(const RobotState& o) const { return !(*this == o); }

private:
    int robot_id_;
    int cell_;
    int orientation_;
    Act current_action_;
    int counter_count_;
    int counter_max_;
    int delay_min_;
    int delay_max_;
    bool in_delay_;
    int simulation_tick_;
};

}  // namespace atlas
