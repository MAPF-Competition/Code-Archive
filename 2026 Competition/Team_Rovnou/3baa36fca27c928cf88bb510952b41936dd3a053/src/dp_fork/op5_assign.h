#pragma once
// F3 --- the full JOINT ASSIGNMENT engine core: greedy build in robot_power
// order + single-blocker reconstruction (priority inheritance) + multi-blocker
// skip, over the ONE reservation authority (op5_reservation.h) and the canonical
// pool (op5_pool.h).
//
// THE ORDER (owner): abolish 1-step generation. Every committed action heads a
// 5-slot operation whose whole 5-slot outcome was scored and survived JOINT
// selection. This node produces that joint selection. It is the DECISIVE node:
// its 4-agent one-cell-corridor probe is the differential gate against the KILLED
// (loc,ori) greedy -- the corrected L4 diagnosis is that the old engine's
// reservation was already (t,cell) and it was the reconstruction-free joint
// assignment that jammed. The reconstruction search below is what that engine
// lacked.
//
// FROM THE REFERENCE (pibts.cpp:535-616 build, :192-195 update_score, :12-26
// consider), written FRESH -- does NOT include epibt_core.h (the killed form).
//   * greedy build in robot_power order (:675-727);
//   * single blocker (get_used == one id) -> detach + recurse (priority
//     inheritance), generation-stamped visited set forbids re-entering a robot
//     in one chain (:363-458 try_build's visited guard);
//   * multi blocker (get_used == -2 / kMulti) -> SKIP, never recurse;
//   * WWWWW (op0) is the guaranteed 5-slot fallback hold, reserved like any op --
//     NO post-hoc rotation (pibts.cpp:996-1007 is NOT ported, §1 / L12);
//   * one INTEGER objective, cur_score = Sum_r (smart_dist(r,op0) -
//     smart_dist(r,chosen)) * robot_power[r], maintained incrementally through the
//     reservation ScoreHook; a placement is accepted iff it does not lower the
//     objective (consider). robot_power is an INTEGER rank weight (no float in any
//     decision -- L11 determinism).
//
// COMPLETE-OR-REFUSE (§1 / L12): every robot ends with a valid reserved op; a
// robot that can place nothing better than the hold keeps op0. The output is
// ALWAYS the whole fleet; it is NEVER a partial fleet and NEVER a 1-step PIBT
// fallback. The [OP5] funnel names the outcome.
//
// FRAMEWORK-FREE / DESIGN FOR TESTABILITY: the engine takes an injected GridView
// {rows, cols, walls} and an injected Heuristic `int h(robot, cell)` -- no
// SharedEnvironment, no boost -- so the corridor probe runs on a tiny fixture.
// The production distance currency (get_gp_h) is wired by the Commit node (F5),
// not here.

#include <cstdint>
#include <functional>
#include <vector>

#include "op5_pool.h"
#include "op5_reservation.h"
#include "op5_telemetry.h"
#include "op5_types.h"

namespace DPFork {
namespace Op5 {

// One robot's planning input: current pose + goal cell. goal_cell < 0 means "no
// target" (idle) -- no [KEK] target-hit bonus, the heuristic still ranks ops.
struct RobotState {
    int cell = 0;
    int ori = 0;
    int goal_cell = -1;
    std::int64_t task_distance = 0;
    bool has_task = true;
};

// Exact integer-scaled form of the NMS random-map power profile. NMS ranks by
// ascending remaining task-chain distance, normalizes by N+1, and squares the
// result. The common (N+1)^2 denominator is omitted because it cannot change
// assignment ordering or Metropolis relative loss.
std::vector<std::int64_t> nms_random_robot_power(
    const std::vector<RobotState>& robots);

// Per-fleet greedy joint-assignment output.
struct AssignResult {
    std::vector<OpId> ops;  // per-robot chosen op; size == fleet; 0 == WWWWW hold
    Op5Funnel funnel;       // generated/valid/considered/accepted + outcome (§F0)
    std::int64_t score = 0;  // final integer objective Sum progress * power
};

struct AssignConfig {
    std::uint64_t seed = 0;  // splitmix64 tie-break salt (reproducible)
    // Reconstruction toggle. true == the joint-assignment engine (F3). false ==
    // the KILLED reconstruction-free greedy -- the differential the corridor probe
    // measures ON vs OFF (a robot blocked by another can never displace it, so the
    // corridor jams to all-W).
    bool enable_reconstruction = true;
    bool nms_random_power = false;
    // Safety cap on reconstruction work per top-level build (NOT the wall-clock
    // deadline -- F4 owns that). Hitting it aborts the chain to complete-or-refuse
    // (the robot keeps op0), never a partial output.
    std::int64_t reconstruct_budget = 200000;
};

struct SearchResult {
    AssignResult best;
    int iterations_run = 0;
    int accepted = 0;
    int improving = 0;
};

// The greedy joint-assignment engine core. Single-threaded; one assign() at a
// time. Bind a grid + heuristic once, then assign() per planning window.
class JointAssigner {
public:
    JointAssigner(const GridView& grid, Heuristic h, AssignConfig cfg = {});

    // Joint-assign the fleet. COMPLETE-OR-REFUSE: result.ops has exactly
    // robots.size() entries, each a valid reserved op (0 == hold). Deterministic:
    // identical inputs (and seed) -> identical ops and identical funnel.
    AssignResult assign(const std::vector<RobotState>& robots);

    // NMS-shaped within-worker search. The greedy joint assignment is the
    // incumbent, then one robot is destroyed/rebuilt per iteration with a
    // cooling Metropolis acceptance rule. `should_stop` is the production
    // shared-deadline hook; fixed-work tests pass a predicate that stays false.
    SearchResult search(const std::vector<RobotState>& robots,
                        int max_iterations,
                        const std::function<bool()>& should_stop);

    // The final reservation table (valid only immediately after assign()); the
    // test re-runs collides() over it to prove the assignment is collision-free.
    const Reservation& reservation() const { return reservation_; }

private:
    // --- bound configuration ---
    GridView grid_;
    Heuristic h_;
    AssignConfig cfg_;

    // --- per-assign transient state (members: single assign() at a time) ---
    const std::vector<RobotState>* robots_ = nullptr;
    Reservation reservation_;
    std::vector<OpId> desires_;                 // per-robot current op
    std::vector<std::int64_t> power_;           // integer rank weight (N - rank)
    std::vector<std::int64_t> base_key_;        // smart_dist(r, op0), per robot
    std::vector<std::vector<OpId>> cand_;       // per-robot candidate ops (cached)
    std::vector<char> cand_ready_;              // candidate list computed flag
    std::vector<std::uint32_t> visited_;        // per-robot chain visited stamp
    std::uint32_t visited_gen_ = 0;
    std::int64_t cur_score_ = 0;
    std::int64_t old_score_ = 0;                // snapshot at top-of-chain
    std::int64_t counter_ = 0;                  // reconstruction work counter
    Op5Funnel funnel_;
    bool search_mode_ = false;
    std::uint64_t random_state_ = 0;
    double temperature_ = 0.0;
    std::function<bool()> should_stop_;
    int stop_poll_work_ = 0;
    bool stop_requested_ = false;

    // --- helpers ---
    Reservation::Node node_(int r) const;
    const std::vector<OpId>& candidates_(int r);       // build + cache + count valid
    std::int64_t op_key_(int r, OpId opid) const;      // smart_dist key of op
    std::int64_t gain_(int r, OpId opid) const;        // base_key - op_key (>0 == progress)
    void score_add_(int r, OpId opid, int sign);       // ScoreHook body
    bool consider_();
    bool poll_stop_(bool force = false);
    std::uint64_t next_random_();
    double next_unit_();

    // Reserve/unreserve r's op AND update the objective through the ScoreHook.
    void reserve_(int r, OpId opid);
    void unreserve_(int r, OpId opid);

    // Build one robot into the table (its current op must be UN-reserved on
    // entry). Returns: 1 accepted (r left with a reserved op), 2 hard-stop
    // (consider/budget), 0 exhausted (nothing reserved for r). Mirrors the
    // reference build(r,depth,counter) tri-state.
    int build_(int r);

    // Top-of-chain: snapshot score, un-reserve r's op0, build_, restore on fail.
    bool build_top_(int r);

    std::vector<int> build_order_(const std::vector<RobotState>& robots) const;
    AssignResult current_result_() const;
};

}  // namespace Op5
}  // namespace DPFork
