#pragma once
// atlas::integration framework bridge -- the OWNER wiring seam (A0_VERTICAL_SLICE
// nodes I1b + I2) that lets the protected Combined-track framework drive the Atlas
// controller. It exposes process-local FREE FUNCTIONS (not class-method defs) so
// BOTH the LORR_CONTROLLER=atlas gate in the three root entry .cpp AND a future
// lifelong-atlas profile can call the same code path.
//
// This header is framework-FREE: it includes ONLY the standard library and
// forward-declares `class SharedEnvironment; struct Plan;`. The framework value
// types `State`, `Action`, and `ExecutionCommand` (inc/States.h, inc/common.h)
// appear only in the function signatures below; every translation unit that
// includes this header ALSO includes the framework headers FIRST (the three root
// entry .cpp include Entry.h/Executor.h -> common.h; the bridge .cpp includes
// SharedEnv.h -> States.h -> common.h), so those types are always visible here.
// `enum Action : int;` is forward-declared because common.h fixes its underlying
// type; `struct State;` is forward-declared incomplete (only used behind a
// reference); `ExecutionCommand` is an unscoped enum with an implementation-defined
// underlying type and therefore cannot be opaque-declared, so it relies solely on
// the include-order guarantee above.
//
// The .cpp (framework_bridge_entry.cpp) is the ONLY atlas translation unit that
// includes the protected framework headers, and it is matched by the
// standalone/dependency-scan exemption glob integration/framework_*_entry.cpp.
#include <cstdlib>
#include <cstring>
#include <vector>

class SharedEnvironment;
struct Plan;
struct State;
enum Action : int;

namespace atlas {
namespace integration {

// The process-start gate, read ONCE and cached (LORR_CONTROLLER=atlas selects the
// Atlas arm; unset/anything-else keeps the incumbent arm untouched). It is
// safe to call every tick: the getenv happens exactly once, at first call, behind a
// function-local static. Mirrors the existing LORR_PLANNER/LORR_EXEC gates.
inline bool controller_is_atlas() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_CONTROLLER");
        return p != nullptr && std::strcmp(p, "atlas") == 0;
    }();
    return v;
}

// Build (idempotent, thread-safe) the process-local ControllerRuntime + ExecutorCore
// from env->rows/cols/map, env->num_of_agents, and the owner-pinned AgentSize{1.0f}.
// Prints the one-line [ATLAS:CONFIG] engagement banner exactly once. Called from all
// three root initialize() entries (planner-init thread + executor main thread race);
// std::call_once serializes the single build. On a build failure it records a
// degraded state and every downstream call returns the Atlas-safe wait/STOP output --
// NEVER a legacy fallback.
void controller_initialize(SharedEnvironment* env, int preprocess_limit);

// SLOW LOOP (planner thread). Greedy S1 assignment from env's predicted planning-start
// states; writes robot -> task-id (or -1) into `schedule`. Every path returns exactly
// num_of_agents entries; on any failure the whole vector is -1 (no assignment).
void controller_schedule(SharedEnvironment* env, int time_limit,
                         std::vector<int>& schedule);

// SLOW LOOP (planner thread). R1 route head -> J1 certified one-action generation for
// the assignment schedule() just published; writes plan.actions (one Action per robot,
// A3 depth-1: a motion row {FW|CR|CCR} or an empty row for a wait). On failure every
// row is empty (all wait).
void controller_plan(SharedEnvironment* env, int time_limit, Plan& plan);

// FAST LOOP (executor main thread), once per plan cycle. Stages plan.actions onto the
// residual `staged_actions` using the Atlas StagedQueue contract so the result is a
// normalized prefix of normalize(old) ++ normalize(new) -- exactly what the protected
// validate_staged_actions_prefix checks. Writes the predicted next planning-start
// states into `predicted_out`. On failure the residual is kept (a valid prefix) and
// predicted_out mirrors the actual states.
void controller_process_new_plan(SharedEnvironment* env, int sync_limit, Plan& plan,
                                 std::vector<std::vector<Action>>& staged_actions,
                                 std::vector<State>& predicted_out);

// FAST LOOP (executor main thread), EVERY tick. Reads env->system_states +
// env->staged_actions fronts, certifies the whole candidate vector with ExecutorCore,
// and writes exactly num_of_agents GO/STOP commands. On any deadline/failure it emits
// all-STOP -- never a legacy fallback.
void controller_next_command(SharedEnvironment* env, int exec_limit,
                             std::vector<ExecutionCommand>& agent_command);

}  // namespace integration
}  // namespace atlas
