#pragma once
// atlas::Route -- an immutable spatial action sequence produced by the single-
// agent oriented route search (A2; PLANNER_FOUNDATION 2.1, 3.2, 6.1). A Route is
// the planner-level answer to "which FW/CR/CCR actions carry this robot from its
// post-commit boundary to its next errand cell".
//
// TWO PARTS, kept deliberately distinct (PLANNER_FOUNDATION 3.2):
//
//   * committed()  -- an OPTIONAL FrozenPrefix: the motion the robot is already
//                     mid-way through. It is metadata the caller must let COMPLETE
//                     before the suffix runs; it is NOT re-issued as a route step.
//                     A route never fabricates a different spatial action while a
//                     counter is nonzero.
//   * actions()    -- the NEW spatial suffix, a vector of RouteAction motions that
//                     begin AFTER the committed action completes, from the
//                     post-commit boundary (start_cell, start_orientation).
//
// A Route stores ACTIONS, never pointers into a distance table, so it survives
// cache eviction/rebuild unchanged (PLANNER_FOUNDATION 5.3). It is immutable by
// interface: accessors only, no setters, private data written once at
// construction (the RobotState convention).
//
// action_tick_cost() is the exact physical time of the NEW suffix only:
// action_count() * d successful ticks (every FW/CR/CCR costs d). It excludes the
// committed action's remaining ticks, which the caller already owns via
// committed().remaining_ticks(); the two are different quantities and are never
// summed into one field here.
#include <cstddef>
#include <optional>
#include <vector>

#include "core/action.h"        // RouteAction, Act
#include "core/robot_state.h"   // FrozenPrefix

namespace atlas {

class Route {
public:
    // A general route. `start_cell`/`start_orientation` are the POST-COMMIT
    // boundary the suffix begins from (for a committed robot, the state AFTER the
    // committed action completes). `action_tick_cost` must equal actions.size()*d.
    Route(int start_cell, int start_orientation, int goal_cell,
          long long action_tick_cost, std::optional<FrozenPrefix> committed,
          std::vector<RouteAction> actions)
        : start_cell_(start_cell),
          start_orientation_(start_orientation),
          goal_cell_(goal_cell),
          action_tick_cost_(action_tick_cost),
          committed_(committed),
          actions_(std::move(actions)) {}

    // The post-commit boundary the suffix departs from.
    int start_cell() const { return start_cell_; }
    int start_orientation() const { return start_orientation_; }
    // The errand cell the suffix arrives at (any terminal orientation).
    int goal_cell() const { return goal_cell_; }

    // Exact successful-tick cost of the NEW suffix: action_count() * d. Excludes
    // the committed action's remaining ticks.
    long long action_tick_cost() const { return action_tick_cost_; }

    // The committed (frozen) motion the caller must complete before the suffix,
    // or nullopt when the robot planned from an action boundary.
    bool has_committed() const { return committed_.has_value(); }
    const std::optional<FrozenPrefix>& committed() const { return committed_; }

    // The NEW spatial suffix (all RouteAction motions for A2).
    const std::vector<RouteAction>& actions() const { return actions_; }
    std::size_t action_count() const { return actions_.size(); }

    // True when there is no NEW suffix action. Note: an empty() route may still
    // carry a committed head (e.g. a committed FW that itself lands on the goal).
    bool empty() const { return actions_.empty(); }

private:
    int start_cell_;
    int start_orientation_;
    int goal_cell_;
    long long action_tick_cost_;
    std::optional<FrozenPrefix> committed_;
    std::vector<RouteAction> actions_;
};

}  // namespace atlas
