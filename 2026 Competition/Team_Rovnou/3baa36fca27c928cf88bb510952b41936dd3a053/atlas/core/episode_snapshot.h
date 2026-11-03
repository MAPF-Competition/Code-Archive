#pragma once
// atlas::EpisodeSnapshot -- the immutable, deep-copied, framework-FREE value that
// carries EVERYTHING one Atlas planning call reasons over (PLANNER_FOUNDATION 2.1;
// IMPLEMENTATION_PLAN 3.1; A0_VERTICAL_SLICE 6 "I1"; EXECUTOR 2.1). It is built at
// the integration seam (snapshot_adapter) from plain values a framework entry reads
// out of SharedEnvironment, so no framework type ever crosses into the controller.
//
// TWO ROBOT VECTORS, NAMED EXPLICITLY (EXECUTOR 2.1, PLANNER_FOUNDATION 2.1). A
// field named only "states" is FORBIDDEN here, because the 2026 rules run the
// planner from a DIFFERENT vector than the executor:
//   * actual_states          the physical simulator states NOW (system_states),
//                            used by execution/reconciliation and per-tick certify;
//   * planning_start_states  the executor-PREDICTED states after the residual staged
//                            queues (curr/start_states), the start of a newly
//                            appended planner suffix.
// In the A3/A4 one-cadence vertical slice the two are equal (one plan per tick, no
// residual to predict past); they are still carried and named apart so the seam is
// correct the moment A5 introduces asynchronous planning.
//
// Everything else is a DEEP COPY, immutable after construction (accessors only, no
// setters, private data written once -- the RobotState/TaskSnapshot convention):
// map identity (rows, cols, the row-major vector<int> map), the simulation tick, the
// motion-action duration d, the online delay observations, the revealed task pool
// (S1's TaskSnapshot), the accepted assignment vector, and the residual staged-queue
// heads. Because it OWNS the map by value, grid_view() hands out a GridView that
// points into this snapshot's own storage -- valid for the snapshot's lifetime and
// never a pointer into a caller structure.
//
// Framework-FREE: standard library + atlas core/geom headers only.
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

#include "action.h"        // StagedEntry
#include "robot_state.h"   // RobotState
#include "task.h"          // TaskSnapshot
#include "../geom/box_motion.h"  // GridView

namespace atlas {

// One robot's online-revealed delay window (IMPLEMENTATION_PLAN 3.1 "delay
// observations"). The same window also rides inside each RobotState for the physics
// mirror; this is the explicit per-robot delay channel the framework reveals
// separately, mirrored out by value so safety never depends on a live pointer.
struct DelayObservation {
    int robot_id = -1;
    bool in_delay = false;
    int delay_min = 0;
    int delay_max = 0;
};

class EpisodeSnapshot {
public:
    // All fields are taken by value and MOVED in; the caller's structures are never
    // aliased. Throws std::invalid_argument on an inconsistent shape: a negative
    // dimension, rows*cols != map.size() (checked in 64-bit), d < 1, or any per-robot
    // vector whose length disagrees with the robot count (actual_states.size()).
    EpisodeSnapshot(int rows, int cols, std::vector<int> map, int simulation_tick,
                    int action_duration, std::vector<RobotState> actual_states,
                    std::vector<RobotState> planning_start_states,
                    std::vector<DelayObservation> delay_observations,
                    std::vector<TaskSnapshot> tasks,
                    std::vector<int> accepted_assignments,
                    std::vector<std::optional<StagedEntry>> staged_queue_heads)
        : rows_(rows),
          cols_(cols),
          map_(std::move(map)),
          simulation_tick_(simulation_tick),
          action_duration_(action_duration),
          actual_states_(std::move(actual_states)),
          planning_start_states_(std::move(planning_start_states)),
          delay_observations_(std::move(delay_observations)),
          tasks_(std::move(tasks)),
          accepted_assignments_(std::move(accepted_assignments)),
          staged_queue_heads_(std::move(staged_queue_heads)) {
        if (rows_ < 0 || cols_ < 0) {
            throw std::invalid_argument("EpisodeSnapshot: negative dimension");
        }
        const long long cells =
            static_cast<long long>(rows_) * static_cast<long long>(cols_);
        if (cells != static_cast<long long>(map_.size())) {
            throw std::invalid_argument("EpisodeSnapshot: rows*cols != map.size()");
        }
        if (action_duration_ < 1) {
            throw std::invalid_argument("EpisodeSnapshot: action_duration (d) < 1");
        }
        const std::size_t n = actual_states_.size();
        if (planning_start_states_.size() != n) {
            throw std::invalid_argument(
                "EpisodeSnapshot: actual/planning-start robot count mismatch");
        }
        if (delay_observations_.size() != n) {
            throw std::invalid_argument(
                "EpisodeSnapshot: delay_observations length != robot count");
        }
        if (accepted_assignments_.size() != n) {
            throw std::invalid_argument(
                "EpisodeSnapshot: accepted_assignments length != robot count");
        }
        if (staged_queue_heads_.size() != n) {
            throw std::invalid_argument(
                "EpisodeSnapshot: staged_queue_heads length != robot count");
        }
    }

    // ---- map identity -------------------------------------------------------
    int rows() const { return rows_; }
    int cols() const { return cols_; }
    const std::vector<int>& map() const { return map_; }
    // A GridView into this snapshot's OWN map storage (valid for its lifetime).
    GridView grid_view() const { return GridView{rows_, cols_, &map_}; }

    // ---- time and duration --------------------------------------------------
    int simulation_tick() const { return simulation_tick_; }
    int action_duration() const { return action_duration_; }  // d

    // ---- the two explicitly named robot vectors -----------------------------
    const std::vector<RobotState>& actual_states() const { return actual_states_; }
    const std::vector<RobotState>& planning_start_states() const {
        return planning_start_states_;
    }

    // ---- delay, tasks, assignment, staged heads -----------------------------
    const std::vector<DelayObservation>& delay_observations() const {
        return delay_observations_;
    }
    const std::vector<TaskSnapshot>& tasks() const { return tasks_; }
    const std::vector<int>& accepted_assignments() const {
        return accepted_assignments_;
    }
    // Per robot: the front StagedEntry of its residual staged queue, or nullopt for
    // an empty queue. This is the residual-queue provenance the executor reconciles
    // a mid-action commit against (EXECUTOR 5.1) and the planner ties its
    // planning-start state to (PLANNER_FOUNDATION 2.1).
    const std::vector<std::optional<StagedEntry>>& staged_queue_heads() const {
        return staged_queue_heads_;
    }

    int robot_count() const { return static_cast<int>(actual_states_.size()); }
    int task_count() const { return static_cast<int>(tasks_.size()); }

private:
    int rows_;
    int cols_;
    std::vector<int> map_;
    int simulation_tick_;
    int action_duration_;
    std::vector<RobotState> actual_states_;
    std::vector<RobotState> planning_start_states_;
    std::vector<DelayObservation> delay_observations_;
    std::vector<TaskSnapshot> tasks_;
    std::vector<int> accepted_assignments_;
    std::vector<std::optional<StagedEntry>> staged_queue_heads_;
};

}  // namespace atlas
