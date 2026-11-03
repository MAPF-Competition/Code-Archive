// N2 (S3b recovery plan section 4): ACCEPTANCE GUARD + HOLD-STREAK VISIBILITY.
//
// The S3 HARM shipped through an acceptance that was UNCONDITIONAL: the controller
// adopted any `complete` LLLG plan (root-cause link 6), so an 87%-wait plan drained
// the executor window after window, and the liveness net could not see it (link 8:
// all_wait_streak_max stayed 0 through the entire collapse -- a few robots always
// move, so an ALL-wait detector is structurally blind to an 87% hold).
//
// N2 is the mechanism-independent defense:
//
//   * THE GUARD: a complete LLLG plan is adopted ONLY if its TOTAL motion supply is
//     >= what the continuity rollout would supply. Supply is total motions, NOT a
//     per-slot share: the staged queue carries motions only (waits are never staged,
//     exec/stage_prefix.h), so every planned motion is real supply and a per-slot
//     normalisation is not an executor quantity. The first shipped comparator WAS
//     per-slot, and the diag harness measured it rejecting 53/60 healthy windows --
//     LLLG's 5-slot rows with terminal-hold tails lost the share comparison to
//     4-slot rollout rows while supplying no fewer motions (last-20 proxy 47 vs 53).
//     Otherwise the rollout is published, the window is booked kContinuity, and the
//     rejection is COUNTED -- the guard is measured, not assumed.
//   * THE STREAK: per robot, consecutive PUBLISHED windows with an errand and no
//     motion; the fleet max is surfaced on the [ATLAS:LLLG] line. Visibility only.
//
// Framework-FREE: stdlib + atlas headers only. Convention: check()/g_fail/main.
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/episode_snapshot.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "joint/lllg/planner.h"
#include "joint/lllg/telemetry.h"
#include "joint/pibt.h"
#include "runtime/deadline.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ControllerRuntime;
using atlas::Deadline;
using atlas::EpisodeSnapshot;
using atlas::GridView;
using atlas::LllgOutcome;
using atlas::LllgTelemetry;
using atlas::PibtPlan;
using atlas::RobotState;
using atlas::RuntimeParams;
using atlas::SnapshotInputs;
using atlas::TaskObservation;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_guard: FAIL: %s\n", what);
    }
}

constexpr int kRobots = 6;
constexpr int kHorizon = 5;
constexpr int kDuration = 3;

PibtPlan plan_of(std::vector<std::vector<Act>> rows) {
    PibtPlan p;
    p.actions = std::move(rows);
    return p;
}

std::vector<Act> row(int motions, int waits) {
    std::vector<Act> r;
    for (int i = 0; i < motions; ++i) r.push_back(Act::FW);
    for (int i = 0; i < waits; ++i) r.push_back(Act::W);
    return r;
}

// ---- 1. THE DECISION RULE, PURE ------------------------------------------------------

void the_guard_rejects_a_wait_heavy_plan_and_adopts_a_motion_rich_one() {
    // The measured harm's shape: ~87% waits against a rollout that mostly moves.
    std::vector<std::vector<Act>> harm;
    std::vector<std::vector<Act>> healthy;
    for (int r = 0; r < kRobots; ++r) {
        harm.push_back(row(r == 0 ? 4 : 0, r == 0 ? 1 : 5));  // 4 motions / 30 slots
        healthy.push_back(row(4, 1));                          // 24 motions / 30 slots
    }
    check(!atlas::lllg_guard_adopts(plan_of(harm), plan_of(healthy)),
          "GUARD: the 87%-wait plan is REJECTED against a motion-rich rollout");
    check(atlas::lllg_guard_adopts(plan_of(healthy), plan_of(harm)),
          "GUARD: a motion-rich LLLG plan is adopted over a wait-heavy rollout");
    check(atlas::lllg_guard_adopts(plan_of(healthy), plan_of(healthy)),
          "GUARD: EQUAL supply adopts -- ties keep LLLG's authority (>=)");
}

void the_guard_compares_total_supply_because_waits_are_never_staged() {
    // LLLG's longer row carries MORE motions (5 > 3) behind terminal-hold padding.
    // Every one of those motions is staged (waits are skipped, never queued), so the
    // longer row is MORE supply and must adopt. The per-slot share rule this replaces
    // rejected exactly this shape 53/60 windows on the diag harness -- a healthy plan
    // punished for its padding, not its motion.
    const PibtPlan lllg_more = plan_of({row(5, 5)});    // 5 motions, 10 slots
    const PibtPlan roll = plan_of({row(3, 2)});         // 3 motions,  5 slots
    check(atlas::lllg_guard_adopts(lllg_more, roll),
          "SUPPLY: more total motions adopts, whatever the row lengths");
    const PibtPlan lllg_less = plan_of({row(2, 8)});    // 2 motions, 10 slots
    check(!atlas::lllg_guard_adopts(lllg_less, roll),
          "SUPPLY: fewer total motions is rejected -- padding cannot hide a shortfall");
    const PibtPlan lllg_eq = plan_of({row(3, 7)});      // 3 motions, 10 slots
    check(atlas::lllg_guard_adopts(lllg_eq, roll),
          "SUPPLY: equal total motions adopts across different row lengths (>=)");
}

void empty_plans_have_defined_verdicts() {
    const PibtPlan none = plan_of({});
    const PibtPlan idle = plan_of({row(0, 5)});
    const PibtPlan moving = plan_of({row(5, 0)});
    check(atlas::lllg_guard_adopts(moving, none),
          "EDGE: a rollout with zero slots supplies nothing -- LLLG adopts");
    check(atlas::lllg_guard_adopts(idle, none),
          "EDGE: even an all-wait LLLG plan beats a rollout that has no slots");
    check(!atlas::lllg_guard_adopts(none, moving),
          "EDGE: a zero-slot LLLG plan never outranks a rollout that moves");
    check(atlas::lllg_guard_adopts(none, idle),
          "EDGE: a zero-slot LLLG plan against a motionless rollout adopts");
    check(atlas::lllg_guard_adopts(none, none), "EDGE: both empty adopts (0 >= 0)");
}

void rotations_are_motions_and_na_is_not() {
    // X2's lesson lives here too: rotation advice was kept because CR/CCR CLAIM a
    // neighbour -- and the guard must price them as supply, or a turning fleet
    // (maze corners) would be rejected for the crime of steering.
    const PibtPlan turning = plan_of({{Act::CR, Act::CCR, Act::FW, Act::W, Act::W}});
    const PibtPlan waiting = plan_of({{Act::W, Act::W, Act::FW, Act::W, Act::NA}});
    check(atlas::lllg_guard_adopts(turning, waiting),
          "MOTION: CR/CCR count as supply (3/5 >= 1/5)");
    check(!atlas::lllg_guard_adopts(waiting, turning),
          "MOTION: W and NA are NOT supply (1/5 < 3/5)");
}

// ---- 2. THE HOLD STREAK, PURE --------------------------------------------------------

void the_streak_rises_on_consecutive_holds_and_resets_on_motion() {
    // Robot 0 holds with an errand; robot 1 holds with NO errand (legitimately idle).
    const std::vector<std::vector<Act>> hold = {row(0, 5), row(0, 5)};
    const std::vector<std::vector<Act>> move = {row(1, 4), row(0, 5)};
    const std::vector<int> goals = {42, -1};
    std::vector<int> streaks(2, 0);

    check(atlas::lllg_hold_streak_update(hold, goals, streaks) == 1 && streaks[0] == 1,
          "STREAK: the first hold window books 1");
    check(atlas::lllg_hold_streak_update(hold, goals, streaks) == 2 && streaks[0] == 2,
          "STREAK: the second consecutive hold window books 2");
    check(atlas::lllg_hold_streak_update(hold, goals, streaks) == 3 && streaks[0] == 3,
          "STREAK: the third consecutive hold window books 3 -- it RISES");
    check(streaks[1] == 0,
          "STREAK: a robot with NO errand never accrues -- idle is not starved");
    check(atlas::lllg_hold_streak_update(move, goals, streaks) == 0 && streaks[0] == 0,
          "STREAK: one published motion RESETS the streak to zero");
}

void a_rotation_resets_and_a_lost_errand_resets() {
    const std::vector<int> goals = {42};
    std::vector<int> streaks(1, 0);
    const std::vector<std::vector<Act>> hold = {row(0, 5)};
    atlas::lllg_hold_streak_update(hold, goals, streaks);
    atlas::lllg_hold_streak_update(hold, goals, streaks);
    check(streaks[0] == 2, "PREMISE: two hold windows accrued");

    const std::vector<std::vector<Act>> turn = {{Act::W, Act::CR, Act::W, Act::W, Act::W}};
    check(atlas::lllg_hold_streak_update(turn, goals, streaks) == 0,
          "STREAK: a rotation is a motion -- a steering robot is not a held robot");

    atlas::lllg_hold_streak_update(hold, goals, streaks);
    check(streaks[0] == 1, "PREMISE: the streak re-accrues after the reset");
    const std::vector<int> no_goals = {-1};
    check(atlas::lllg_hold_streak_update(hold, no_goals, streaks) == 0 && streaks[0] == 0,
          "STREAK: losing the errand resets -- 'with an errand' is part of the predicate");
}

void the_max_is_over_the_fleet_and_an_empty_row_is_a_hold() {
    const std::vector<int> goals = {7, 9};
    std::vector<int> streaks = {0, 0};
    // Robot 0 holds every window; robot 1 alternates. An EMPTY row published for an
    // errand robot is a hold: nothing was supplied, which is exactly what the streak
    // exists to surface.
    const std::vector<std::vector<Act>> both_hold = {row(0, 5), {}};
    const std::vector<std::vector<Act>> one_moves = {row(0, 5), row(2, 3)};
    atlas::lllg_hold_streak_update(both_hold, goals, streaks);
    atlas::lllg_hold_streak_update(one_moves, goals, streaks);
    const long long mx = atlas::lllg_hold_streak_update(both_hold, goals, streaks);
    check(mx == 3 && streaks[0] == 3 && streaks[1] == 1,
          "STREAK: the surfaced value is the FLEET MAX of per-robot streaks");
}

// ---------------------------------------------------------------- the fixture ----
// Byte-for-byte the loader and construction discipline of lllg_planner_test.cpp.

struct LoadedMap {
    bool ok = false;
    int rows = 0;
    int cols = 0;
    std::vector<int> cells;
};

LoadedMap load_map(const std::string& relative) {
    const std::string roots[] = {"../", "", "../../"};
    for (const std::string& root : roots) {
        std::ifstream f(root + relative);
        if (!f.is_open()) continue;
        LoadedMap m;
        std::string line;
        std::getline(f, line);
        std::getline(f, line);
        m.rows = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);
        m.cols = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);
        m.cells.assign(static_cast<std::size_t>(m.rows) * static_cast<std::size_t>(m.cols), 0);
        for (int r = 0; r < m.rows; ++r) {
            if (!std::getline(f, line)) return LoadedMap{};
            if (static_cast<int>(line.size()) < m.cols) return LoadedMap{};
            for (int c = 0; c < m.cols; ++c) {
                const char ch = line[static_cast<std::size_t>(c)];
                m.cells[static_cast<std::size_t>(r) * static_cast<std::size_t>(m.cols) +
                        static_cast<std::size_t>(c)] = (ch == '@' || ch == 'T') ? 1 : 0;
            }
        }
        m.ok = true;
        return m;
    }
    return LoadedMap{};
}

struct Fixture {
    LoadedMap map;
    std::vector<RobotState> robots;
    std::vector<TaskObservation> tasks;

    bool build(const std::string& relative) {
        map = load_map(relative);
        if (!map.ok) return false;
        std::vector<int> free_cells;
        for (int i = 0; i < map.rows * map.cols; ++i) {
            if (map.cells[static_cast<std::size_t>(i)] == 0) free_cells.push_back(i);
        }
        const std::size_t n_free = free_cells.size();
        for (int r = 0; r < kRobots; ++r) {
            const int cell = free_cells[static_cast<std::size_t>(r) * 97 % n_free];
            robots.push_back(
                RobotState(r, cell, atlas::kEast, Act::NA, 0, kDuration, 0, 0, false, 0));
        }
        for (int t = 0; t < kRobots; ++t) {
            TaskObservation ob;
            ob.task_id = 100 + t;
            ob.ordered_locations = {free_cells[static_cast<std::size_t>(t) * 211 % n_free],
                                    free_cells[static_cast<std::size_t>(t) * 331 % n_free]};
            tasks.push_back(ob);
        }
        return true;
    }

    GridView grid() const { return GridView{map.rows, map.cols, &map.cells}; }

    // A free 4-neighbour of `cell`, or -1. Used to build the adjacent-goal fixture.
    int free_neighbour(int cell) const {
        const int r = cell / map.cols;
        const int c = cell % map.cols;
        const int dr[4] = {0, 1, 0, -1};
        const int dc[4] = {1, 0, -1, 0};
        for (int k = 0; k < 4; ++k) {
            const int nr = r + dr[k];
            const int nc = c + dc[k];
            if (nr < 0 || nr >= map.rows || nc < 0 || nc >= map.cols) continue;
            const int nb = nr * map.cols + nc;
            if (map.cells[static_cast<std::size_t>(nb)] == 0) return nb;
        }
        return -1;
    }
};

EpisodeSnapshot snapshot_of(const Fixture& fx) {
    SnapshotInputs in;
    in.rows = fx.map.rows;
    in.cols = fx.map.cols;
    in.map = fx.map.cells;
    in.simulation_tick = 0;
    in.action_duration = kDuration;
    for (const RobotState& s : fx.robots) in.actual.push_back(atlas::observe(s));
    in.planning_start = in.actual;
    in.tasks = fx.tasks;
    in.accepted_assignments.assign(static_cast<std::size_t>(kRobots), -1);
    in.staged_head_actions.assign(static_cast<std::size_t>(kRobots), -1);
    return atlas::build_snapshot(in);
}

RuntimeParams params_of(bool knob_on) {
    RuntimeParams p;
    p.small_lllg = knob_on;
    return p;
}

// ---- 3. THE CONTROLLER: a motion-rich window is adopted, and says so ----------------

void a_motion_rich_lllg_window_is_adopted_and_the_count_stays_zero(const Fixture& fx) {
    ControllerRuntime planner(fx.grid(), AgentSize{1.0f}, kRobots, params_of(true));
    check(planner.small_lllg_active(), "PREMISE: the maze signature resolves active");
    const EpisodeSnapshot snap = snapshot_of(fx);
    const AssignmentGeneration asg = planner.schedule(snap);
    for (int w = 0; w < 3; ++w) {
        planner.plan(snap, asg, Deadline::unlimited(), kHorizon);
        check(planner.last_lllg_outcome() == LllgOutcome::kSelected,
              "ADOPTED: a motion-rich LLLG plan passes the guard (outcome=selected)");
    }
    check(planner.lllg_guard_rejections() == 0,
          "ADOPTED: three adopted windows count ZERO guard rejections");
    const LllgTelemetry tel = planner.last_lllg_telemetry();
    check(tel.guard_rejections == 0,
          "STAMP: the window's account carries the running rejection total (0)");
    check(tel.hold_streak_max == planner.lllg_hold_streak_max(),
          "STAMP: the window's account carries the fleet-max hold streak");
    check(tel.closes(), "and the section-9 conservation laws still hold");
}

// ---- 4. THE CONTROLLER: a wait-heavy window is rejected FOR THE ROLLOUT, and counted -

void a_wait_heavy_lllg_window_is_rejected_for_the_rollout_and_counted(const Fixture& fx) {
    // THE DETERMINISTIC UNDER-SUPPLY WITNESS. Under the total-supply rule, padding is
    // not a shortfall -- so the old adjacent-goal fixture (one motion plus terminal
    // holds against a one-slot rollout) is now an EQUAL-supply tie that correctly
    // adopts (asserted in the adoption test below). What still MUST reject is a plan
    // that supplies genuinely FEWER motions, and the cheapest deterministic way to
    // manufacture one end-to-end is depth: the controller plans the rollout at
    // horizon 8 (rows of 8 slots, far goals, sparse fleet -- nearly every slot a
    // motion, ~40+ total), while LLLG's registered profile is capped at 5 slots
    // (at most 30 motions). The rollout out-supplies LLLG by construction and the
    // guard must prefer it.
    const EpisodeSnapshot snap = snapshot_of(fx);

    ControllerRuntime on(fx.grid(), AgentSize{1.0f}, kRobots, params_of(true));
    check(on.small_lllg_active(), "PREMISE: the fixture is still the registered maze");
    const AssignmentGeneration asg = on.schedule(snap);
    on.plan(snap, asg, Deadline::unlimited(), /*horizon=*/8);

    check(on.last_lllg_outcome() == LllgOutcome::kContinuity,
          "REJECTED: the wait-heavy LLLG window is booked kContinuity");
    check(on.lllg_guard_rejections() == 1, "REJECTED: and the rejection is COUNTED");
    const LllgTelemetry tel = on.last_lllg_telemetry();
    check(tel.guard_rejections == 1, "STAMP: the count reaches the printed account");
    check(tel.published_slots == 0,
          "LEDGER: a rejected plan publishes NOTHING -- the fallback's plan is not "
          "LLLG's plan, and the slot ladder must say so");
    check(tel.continuity_uses > 0, "LEDGER: the continuity use is booked by name");
    check(tel.closes(), "LEDGER: the conservation laws survive the rejection");
    check(on.accepted_lllg_generation() < 0,
          "SEED: a rejected plan mints NO accepted seed -- it was never published");

    // IN FAVOUR OF THE ROLLOUT, literally: the published bytes are the bytes the
    // knob-off controller publishes for the SAME snapshot.
    ControllerRuntime off(fx.grid(), AgentSize{1.0f}, kRobots, params_of(false));
    const AssignmentGeneration asg_off = off.schedule(snap);
    off.plan(snap, asg_off, Deadline::unlimited(), /*horizon=*/8);
    check(on.order_schedules() == off.order_schedules(),
          "REJECTED: the published schedule IS the continuity rollout's, byte for byte");

    // The count is a RUNNING TOTAL: replanning the same snapshot rejects again.
    on.plan(snap, asg, Deadline::unlimited(), /*horizon=*/8);
    check(on.lllg_guard_rejections() == 2 && on.last_lllg_telemetry().guard_rejections == 2,
          "REJECTED: the second rejected window counts 2 -- the total accumulates");

    // The streak instrument reads the PUBLISHED rows -- on a rejected window that is
    // the rollout, not LLLG's plan. So the expected fleet max is derived from the very
    // bytes this test already pinned: a robot whose published row carries no motion
    // held in BOTH published windows (same snapshot twice) and reads 2; if the rollout
    // moved everyone, the max is 0. Either way the streak must equal what was
    // published -- rejection is defense, and only a robot the ROLLOUT itself held may
    // accrue.
    long long expected_streak = 0;
    for (const std::vector<Act>& r : on.order_schedules()) {
        bool moved_row = false;
        for (const Act a : r) {
            if (atlas::is_motion(a)) moved_row = true;
        }
        if (!moved_row) expected_streak = 2;  // held in both published windows
    }
    check(on.lllg_hold_streak_max() == expected_streak,
          "STREAK: the fleet max equals what the PUBLISHED rows say -- no more, no less");

    // Determinism: an identical controller over the identical snapshot reproduces
    // the identical verdict and counters.
    ControllerRuntime rerun(fx.grid(), AgentSize{1.0f}, kRobots, params_of(true));
    const AssignmentGeneration asg2 = rerun.schedule(snap);
    rerun.plan(snap, asg2, Deadline::unlimited(), /*horizon=*/8);
    check(rerun.last_lllg_outcome() == LllgOutcome::kContinuity &&
              rerun.lllg_guard_rejections() == 1,
          "DETERMINISM: the same snapshot reproduces the same rejection");
}

// ---- 4b. THE ARTIFACT THE TOTAL RULE REMOVES: equal-supply padding adopts -------------

void equal_supply_padding_is_adopted_not_rejected(const Fixture& fx) {
    // The per-slot comparator's measured failure shape: every robot one step from its
    // errand, LLLG rows = one motion + terminal holds, rollout rows = one motion.
    // Equal TOTAL supply (one motion per robot on both sides) -- the padding is not a
    // shortfall, and substituting the rollout would gain the fleet nothing. The old
    // rule rejected this 53/60 windows on the diag harness; the total rule adopts it.
    Fixture adj = fx;
    for (int t = 0; t < kRobots; ++t) {
        const int nb = adj.free_neighbour(adj.robots[static_cast<std::size_t>(t)].cell());
        check(nb >= 0, "PREMISE: every fixture robot has a free neighbour");
        adj.tasks[static_cast<std::size_t>(t)].ordered_locations = {
            nb, adj.robots[static_cast<std::size_t>(t)].cell()};
    }
    const EpisodeSnapshot snap = snapshot_of(adj);
    ControllerRuntime on(adj.grid(), AgentSize{1.0f}, kRobots, params_of(true));
    const AssignmentGeneration asg = on.schedule(snap);
    on.plan(snap, asg, Deadline::unlimited(), /*horizon=*/1);
    check(on.last_lllg_outcome() == LllgOutcome::kSelected,
          "PADDING: equal total supply is ADOPTED -- padding is not a shortfall");
    check(on.lllg_guard_rejections() == 0,
          "PADDING: and the guard counts no rejection for it");
}

// ---- 5. THE OFF PATH: not one byte, not one counter ----------------------------------

void the_off_path_is_byte_identical_and_the_guard_never_runs(const Fixture& fx) {
    // The golden discipline of lllg_planner_test.cpp, applied to N2: with the knob
    // unset the guard must not exist. Two OFF controllers -- one compiled with N2 in
    // the tree (this binary), one conceptual pre-change -- cannot be diffed here, so
    // the pinned kOffGolden lives in lllg_planner_test and stays the gate; THIS test
    // asserts the N2 state is inert: no rejection, no streak, no stamped field, and
    // the OFF window's telemetry is the DEFAULT object the pre-change controller held.
    ControllerRuntime off(fx.grid(), AgentSize{1.0f}, kRobots, params_of(false));
    check(!off.small_lllg_active(), "PREMISE: the knob is off");
    const EpisodeSnapshot snap = snapshot_of(fx);
    const AssignmentGeneration asg = off.schedule(snap);
    for (int w = 0; w < 3; ++w) off.plan(snap, asg, Deadline::unlimited(), kHorizon);
    check(off.lllg_guard_rejections() == 0, "OFF: the guard never runs, never counts");
    check(off.lllg_hold_streak_max() == 0, "OFF: no streak is ever tracked");
    const LllgTelemetry tel = off.last_lllg_telemetry();
    check(tel.guard_rejections == 0 && tel.hold_streak_max == 0,
          "OFF: the stamped fields stay the default -- the OFF account is untouched");
}

// ---- 6. THE LINE: both fields reach the printed account ------------------------------

void the_lllg_line_carries_the_guard_and_the_streak() {
    LllgTelemetry tel;
    tel.guidance_paths = 6;
    tel.replanned_paths = 2;
    tel.terminal_hold_paths = 1;
    tel.reused_paths = 3;
    tel.guided_first_choices_requested = 5;
    tel.guided_first_choices_certified = 4;
    tel.seed_slots_reused = 7;
    tel.high_level_nodes_created = 9;
    tel.successors_certified = 8;
    tel.continuity_uses = 0;
    tel.guard_rejections = 3;
    tel.hold_streak_max = 11;

    char buf[512];
    const int n =
        atlas::format_lllg_line(buf, sizeof buf, /*active=*/true, LllgOutcome::kSelected, tel);
    check(n > 0, "N2: an active window formats a line");
    check(std::strcmp(buf,
                      "[ATLAS:LLLG] owner=planner outcome=selected guidance_paths=6 "
                      "replanned=2 terminal_hold=1 gfc_req=5 gfc_cert=4 seed_slots_reused=7 "
                      "high_level_nodes=9 successors_certified=8 continuity_uses=0 "
                      "guard_rejections=3 hold_streak_max=11") == 0,
          "N2: the line is byte-for-byte the registered format, guard and streak included");

    buf[0] = 'x';
    const int off =
        atlas::format_lllg_line(buf, sizeof buf, /*active=*/false, LllgOutcome::kDisabled, tel);
    check(off == 0 && buf[0] == '\0', "N2: an INACTIVE window still emits NOTHING");
}

}  // namespace

int main() {
    the_guard_rejects_a_wait_heavy_plan_and_adopts_a_motion_rich_one();
    the_guard_compares_total_supply_because_waits_are_never_staged();
    empty_plans_have_defined_verdicts();
    rotations_are_motions_and_na_is_not();
    the_streak_rises_on_consecutive_holds_and_resets_on_motion();
    a_rotation_resets_and_a_lost_errand_resets();
    the_max_is_over_the_fleet_and_an_empty_row_is_a_hold();
    the_lllg_line_carries_the_guard_and_the_streak();

    Fixture fx;
    if (!fx.build("example_problems/maze.domain/maps/maze-32-32-2.map")) {
        std::fprintf(stderr, "lllg_guard: FAIL: maze-32-32-2.map not readable\n");
        return 1;
    }
    a_motion_rich_lllg_window_is_adopted_and_the_count_stays_zero(fx);
    a_wait_heavy_lllg_window_is_rejected_for_the_rollout_and_counted(fx);
    equal_supply_padding_is_adopted_not_rejected(fx);
    the_off_path_is_byte_identical_and_the_guard_never_runs(fx);

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_guard: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("lllg_guard: OK (%d checks)\n", g_checks);
    return 0;
}
