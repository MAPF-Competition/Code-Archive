#pragma once
// F5 --- the END-TO-END COMMIT: the facade the planner calls to run the greedy
// five-slot-op engine behind LORR_OP5 (default OFF).
//
// THE ORDER (owner): abolish 1-step generation. Every committed action heads a
// 5-slot operation whose whole 5-slot outcome was scored and survived JOINT
// selection (F3). This node turns that joint selection into a COMPLETE window of
// committed executor actions and wires it into planner.cpp at the sanctioned
// swap point, in the SAME additive shape the WGate/Lns/EPIBT gates use, BEFORE
// the incumbent rollout. When enabled() is false, NOT ONE BYTE of the existing
// path changes (the swap branch is never entered).
//
// TWO SEPARATE NAMED VARIABLES, two separate tests (docs/FIVE_STEP_..._PLAN §1):
//   lookahead_slots = max(kOpLen, num_steps)   // evaluation horizon; the mandate
//                                              // lives here; ALWAYS >= 5
//   commit_slots    = num_steps                // executor contract; the committed
//                                              // depth; UNCHANGED by this plan
// These are NOT the opgen_shadow.h margin arithmetic (its default margin=1 yields
// commit=5 where the live window is 4). The engine evaluates every op over its
// full kOpLen==5 slots and commits only the leading commit_slots of the winner --
// so no committed action is ever drawn from an unevaluated slot.
//
// COMPLETE-OR-REFUSE (§1 / L12): the output is ALWAYS the whole fleet -- the full
// greedy assignment as it stands, or a complete all-W refuse that says so in its
// own funnel counter. On an expired deadline the engine returns that complete
// output; it NEVER falls through to the abolished 1-step PIBT rollout.
//
// TWO LAYERS, so the core is unit-testable on a tiny fixture:
//   * run(GridView, Heuristic, robots, cfg) -> EngineResult  --- FRAMEWORK-FREE
//     decision + commit; the test drives it with an injected grid + heuristic.
//     THIS header. A TU that includes only op5_engine.h pulls in NO
//     SharedEnvironment and NO boost.
//   * plan(actions, env, num_steps, ...)                     --- the framework
//     facade in op5_engine_facade.h / .cpp: builds the fleet nodes from env + the
//     get_gp_h currency (the E0 receipt -- rank via the guide phase, never on raw
//     h), calls run(), and bridges Op5::Action -> ::Action into `actions`. Kept
//     in a SEPARATE header so this core one has no `::Action` symbol to clash
//     with `using namespace DPFork::Op5`.
//
// Determinism (L11): integer-only ordering keys, seeded splitmix64, no rand, no
// float. run() reads no env, reads no gate, mutates no global -- a pure function
// of its inputs, so the OFF path (gate skipped) is byte-identical to the
// incumbent.

#include <cstdint>
#include <vector>

#include "op5_assign.h"  // RobotState, JointAssigner, AssignConfig
#include "op5_pool.h"
#include "op5_telemetry.h"
#include "op5_types.h"

namespace DPFork {
namespace Op5 {

// Per-window engine configuration (framework-free; the facade fills it from env).
struct EngineConfig {
    int num_steps = 4;             // commit_slots source == the executor window.
    std::uint64_t seed = 0;        // splitmix64 tie-break salt (reproducible).
    // Set true by the facade when steady_clock::now() >= episode_deadline. When
    // true, run() returns a COMPLETE all-W refuse -- never a 1-step fallthrough.
    bool deadline_expired = false;
};

// One window's committed fleet output (framework-free: Op5::Action, chars bridge
// to ::Action in the facade). COMPLETE-OR-REFUSE: `actions` has exactly
// robots.size() entries, every entry the same length (commit depth).
struct EngineResult {
    std::vector<std::vector<Action>> actions;  // per robot: committed Op5::Action
    Op5Funnel funnel;                          // the [OP5] funnel (§F0)
    int lookahead_slots = 0;  // evaluation horizon = max(kOpLen, num_steps); >= 5
    int commit_slots = 0;     // executor contract = num_steps; the committed depth
    // Per committed action, the number of slots its source op was evaluated over
    // (== lookahead_slots for all, by construction). The >=5 mandate ledger the
    // op5_contract predicate committed_actions_five_slot_backed() checks.
    std::vector<int> source_op_eval_slots;
};

// FRAMEWORK-FREE engine core: joint-assign (F3) then commit the leading
// commit_slots actions of each robot's chosen 5-slot op. Deterministic:
// identical (grid, h, robots, cfg) -> byte-identical EngineResult. A pure
// function -- reads no gate, no env, mutates no global.
EngineResult run(const GridView& grid, const Heuristic& h,
                 const std::vector<RobotState>& robots, const EngineConfig& cfg);

// Convert an already-evaluated complete assignment into the executor prefix.
// The speculative suffix never crosses this boundary.
EngineResult commit_assignment(const AssignResult& assignment,
                               const std::vector<RobotState>& robots,
                               const EngineConfig& cfg);

}  // namespace Op5
}  // namespace DPFork
