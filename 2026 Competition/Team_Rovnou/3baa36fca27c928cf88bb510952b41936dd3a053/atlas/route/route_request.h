#pragma once
// atlas::RouteRequest -- the immutable input to the single-agent oriented route
// search (A2; PLANNER_FOUNDATION 2.1, 6.1, 9). It names exactly one robot's
// planning-start state, the errand it is routing toward, and the task/errand
// provenance that ties the produced Route back to the assignment it serves.
//
// The `start` RobotState IS the residual/committed provenance: when its counter
// is nonzero it carries the committed motion (via RobotState::frozen_prefix), and
// the search derives the post-commit boundary from it rather than the caller
// passing a second, possibly-inconsistent, "predicted" state. There is one source
// of truth for "where does the suffix begin" and it is this RobotState.
//
// This vertical-slice request deliberately omits the deadline/artifact/guidance/
// reusable-suffix fields sketched in PLANNER_FOUNDATION 9: A2 returns a single
// route with no guidance and no persistent-suffix reuse yet (those are later
// nodes). The deterministic search-effort budget is passed to the search call as
// an explicit expansion cap, not stored on the request.
#include "core/robot_state.h"

namespace atlas {

class RouteRequest {
public:
    // `goal_cell` is the current ordered errand's target cell
    // (task.locations[errand_index]); the search stops at ANY orientation of it.
    // `task_id`/`errand_index` are provenance only (default -1 when a caller
    // routes a bare state in a test) and do not affect the search.
    RouteRequest(RobotState start, int goal_cell, int task_id = -1,
                 int errand_index = -1)
        : start_(start),
          goal_cell_(goal_cell),
          task_id_(task_id),
          errand_index_(errand_index) {}

    const RobotState& start() const { return start_; }
    int goal_cell() const { return goal_cell_; }
    int task_id() const { return task_id_; }
    int errand_index() const { return errand_index_; }

private:
    RobotState start_;
    int goal_cell_;
    int task_id_;
    int errand_index_;
};

}  // namespace atlas
