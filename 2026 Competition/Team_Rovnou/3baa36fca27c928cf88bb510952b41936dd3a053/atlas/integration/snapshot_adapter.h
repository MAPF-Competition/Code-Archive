#pragma once
// atlas::snapshot_adapter -- the PLAIN-VALUE seam between the protected framework
// and the Atlas controller (A0_VERTICAL_SLICE 6 "I1"; IMPLEMENTATION_PLAN 3
// "snapshot_adapter"). A framework entry (the OWNER's I1b) reads ints and vectors
// out of SharedEnvironment -- never handing an Atlas value type a framework object,
// and never handing the controller a framework type -- and this adapter deep-copies
// those plain values into the immutable EpisodeSnapshot. It stores NO pointer into a
// caller structure: every vector is copied by value into the snapshot.
//
// The reverse direction is here too: an Atlas assignment / plan / command batch ->
// the plain vectors a framework entry writes back to the scheduler/planner/executor
// outputs. These are thin field copies (A0_VERTICAL_SLICE 8 lists adapters under the
// compile/smoke boundary, not artificial RED tests); they are exercised end to end
// by controller_runtime_test, which builds every snapshot through build_snapshot.
//
// Framework-FREE: standard library + atlas core headers only. No ../inc, no
// SharedEnv.h, no framework_*_entry.cpp -- those are the owner's I1b node and are
// deliberately absent from everything this worker writes.
#include <optional>
#include <vector>

#include "../core/action.h"            // Act, StagedEntry, TickCommand
#include "../core/episode_snapshot.h"  // EpisodeSnapshot, DelayObservation
#include "../core/plan_generation.h"   // PlanGeneration

namespace atlas {

// One robot's plain observation, exactly the scalars a framework entry reads off a
// SharedEnvironment State/Counter without leaking a framework type. `robot_id` is
// the fleet POSITION and is assigned from the vector index by the adapter, so the
// resolver's ascending-id order is preserved; it is not carried here.
struct RobotObservation {
    int cell = 0;
    int orientation = 0;      // 0 east, 1 south, 2 west, 3 north
    int current_action = to_int(Act::NA);  // Act code 0..4; 4 (NA) == at a boundary
    int counter_count = 0;
    int counter_max = 0;      // d for this robot
    int delay_min = 0;
    int delay_max = 0;
    bool in_delay = false;
};

// One revealed task as plain values (the fields of S1's TaskSnapshot).
struct TaskObservation {
    int task_id = -1;
    int reveal_tick = 0;
    int assigned_robot = -1;
    int next_errand_index = 0;
    std::vector<int> ordered_locations;
};

// Everything one planning call needs, as plain values. `actual` and `planning_start`
// are the two DISTINCT state vectors (system_states vs curr/start_states) named
// apart at the seam. `staged_head_actions[r]` is the residual staged-queue front for
// robot r as an Act code, or -1 for an empty queue (NA (4) is rejected: a queue
// entry is never NA). All vectors are copied; none is aliased into the snapshot.
struct SnapshotInputs {
    int rows = 0;
    int cols = 0;
    std::vector<int> map;
    int simulation_tick = 0;
    int action_duration = 0;  // d
    std::vector<RobotObservation> actual;
    std::vector<RobotObservation> planning_start;
    std::vector<TaskObservation> tasks;
    std::vector<int> accepted_assignments;
    std::vector<int> staged_head_actions;
};

// Build the immutable EpisodeSnapshot from plain values (deep copy). The delay
// observations are derived per robot from `actual` (the physical delay channel).
// Throws std::invalid_argument on an inconsistent shape (mismatched robot counts, an
// out-of-range action/orientation code, an NA staged head) so a malformed seam fails
// loudly at initialization rather than smuggling a bad value into the controller.
EpisodeSnapshot build_snapshot(const SnapshotInputs& in);

// Extract a robot's plain observation FROM an Atlas RobotState -- the inverse field
// copy a test (or a same-process caller) uses to re-enter the seam from controller
// state. Deterministic and total.
RobotObservation observe(const RobotState& state);

// ---- reverse seam: Atlas outputs -> plain vectors the entry writes back --------

// An accepted Atlas assignment (robot -> task id or -1) as the plain vector the
// framework scheduler output expects. A copy, so the entry owns the returned buffer.
std::vector<int> assignment_to_plain(const std::vector<int>& assignment);

// A PlanGeneration's per-robot certified action codes (Act 0..4), the plain form a
// framework entry translates into its Plan. One-action slice: one code per robot.
std::vector<int> plan_actions_to_plain(const PlanGeneration& plan);

// GO/STOP commands as plain int codes (GO == 0, STOP == 1), the plain form a
// framework executor output expects.
std::vector<int> commands_to_plain(const std::vector<TickCommand>& commands);

}  // namespace atlas
