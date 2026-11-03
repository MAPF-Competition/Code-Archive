// P7: THE DEFAULT-OFF VERTICAL SLICE. Framework-FREE: stdlib + atlas headers only.
//
// THE ONE ASSERTION THIS FILE EXISTS FOR is the first one: with the knob unset, the
// controller's action bytes are IDENTICAL to the bytes the PRE-CHANGE controller produced.
// `kOffGolden` below was printed by a throwaway dumper linked against the controller
// BEFORE a line of P7 was written -- it is not a re-derivation of the new code's own
// output, which would assert nothing at all. Any edit that perturbs the OFF path, by so
// much as a rotation, turns this file red.
//
// The rest of the file refuses the three ways a gated mechanism lies about itself:
//
//   * IT RAN WHEN IT WAS NOT ASKED. An `on` knob on an UNREGISTERED map must reproduce
//     the same golden -- the planner is not merely inactive, it is never called.
//   * IT WAS ASKED AND DID NOTHING. An active arm that emits the same bytes as the
//     greedy rollout has engaged nothing, so the guidance/successor/selection counters
//     are asserted, and the plan is required to actually differ.
//   * CONTINUITY WAS COUNTED AS ENGAGEMENT. When the search returns no complete
//     certified edge the fleet runs the EXISTING pibt_rollout. That window is booked
//     kContinuity and contributes ZERO action slots to the LLLG ledger, because a
//     mechanism credited with the plan its fallback produced is a mechanism that can
//     never be killed.
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/episode_snapshot.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/resolution_kernel.h"
#include "geom/action_tube.h"
#include "geom/box_motion.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "joint/goal_distance.h"
#include "joint/lllg/planner.h"
#include "runtime/deadline.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ControllerRuntime;
using atlas::Deadline;
using atlas::EpisodeSnapshot;
using atlas::GoalDistance;
using atlas::GridView;
using atlas::LllgOutcome;
using atlas::LllgTelemetry;
using atlas::PlanGeneration;
using atlas::RobotState;
using atlas::RuntimeParams;
using atlas::SmallLllgProfile;
using atlas::SmallLllgRequest;
using atlas::SmallLllgResult;
using atlas::SnapshotInputs;
using atlas::TaskObservation;
using atlas::TubeState;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_planner: FAIL: %s\n", what);
    }
}

// ---------------------------------------------------------------- the golden ----
//
// Printed by the PRE-CHANGE controller on the fixture below (8 windows x 6 robots, the
// FULL order schedule with its planned waits still at their true slots). Format, per
// (window, robot): the row length, then that many action ints (FW=0 CR=1 CCR=2 W=3).
const int kOffGolden[] = {
    /*w0 r0*/ 5, 3, 3, 3, 3, 3,
    /*w0 r1*/ 5, 1, 1, 0, 2, 0,
    /*w0 r2*/ 5, 1, 0, 1, 0, 2,
    /*w0 r3*/ 5, 1, 0, 0, 0, 1,
    /*w0 r4*/ 5, 1, 0, 0, 0, 0,
    /*w0 r5*/ 5, 2, 0, 0, 0, 0,
    /*w1 r0*/ 5, 3, 3, 3, 3, 3,
    /*w1 r1*/ 5, 1, 0, 2, 0, 0,
    /*w1 r2*/ 5, 0, 1, 0, 2, 0,
    /*w1 r3*/ 5, 0, 0, 0, 1, 0,
    /*w1 r4*/ 5, 0, 0, 0, 0, 2,
    /*w1 r5*/ 5, 0, 0, 0, 0, 1,
    /*w2 r0*/ 5, 3, 3, 3, 3, 3,
    /*w2 r1*/ 5, 0, 2, 0, 0, 2,
    /*w2 r2*/ 5, 1, 0, 2, 0, 0,
    /*w2 r3*/ 5, 0, 0, 1, 0, 0,
    /*w2 r4*/ 5, 0, 0, 0, 2, 0,
    /*w2 r5*/ 5, 0, 0, 0, 1, 0,
    /*w3 r0*/ 5, 3, 3, 3, 3, 3,
    /*w3 r1*/ 5, 2, 0, 0, 2, 0,
    /*w3 r2*/ 5, 0, 2, 0, 0, 0,
    /*w3 r3*/ 5, 0, 1, 0, 0, 0,
    /*w3 r4*/ 5, 0, 0, 2, 0, 0,
    /*w3 r5*/ 5, 0, 0, 1, 0, 0,
    /*w4 r0*/ 5, 3, 3, 3, 3, 3,
    /*w4 r1*/ 5, 0, 0, 2, 0, 0,
    /*w4 r2*/ 5, 2, 0, 0, 0, 2,
    /*w4 r3*/ 5, 1, 0, 0, 0, 0,
    /*w4 r4*/ 5, 0, 2, 0, 0, 0,
    /*w4 r5*/ 5, 0, 1, 0, 0, 0,
    /*w5 r0*/ 5, 3, 3, 3, 3, 3,
    /*w5 r1*/ 5, 0, 2, 0, 0, 0,
    /*w5 r2*/ 5, 0, 0, 0, 2, 0,
    /*w5 r3*/ 5, 0, 0, 0, 0, 0,
    /*w5 r4*/ 5, 2, 0, 0, 0, 1,
    /*w5 r5*/ 5, 1, 0, 0, 0, 2,
    /*w6 r0*/ 5, 3, 3, 3, 3, 3,
    /*w6 r1*/ 5, 2, 0, 0, 0, 0,
    /*w6 r2*/ 5, 0, 0, 2, 0, 0,
    /*w6 r3*/ 5, 0, 0, 0, 0, 0,
    /*w6 r4*/ 5, 0, 0, 0, 1, 0,
    /*w6 r5*/ 5, 0, 0, 0, 2, 0,
    /*w7 r0*/ 5, 3, 3, 3, 3, 3,
    /*w7 r1*/ 5, 0, 0, 0, 0, 0,
    /*w7 r2*/ 5, 0, 2, 0, 0, 0,
    /*w7 r3*/ 5, 0, 0, 0, 0, 2,
    /*w7 r4*/ 5, 0, 0, 1, 0, 0,
    /*w7 r5*/ 5, 0, 0, 2, 0, 0,
};

constexpr int kWindows = 8;
constexpr int kRobots = 6;
constexpr int kHorizon = 5;
constexpr int kDuration = 3;

// ---------------------------------------------------------------- the fixture ----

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

// The SAME construction the golden dumper used: derived from the map's free cells by
// integer arithmetic alone, so the fixture is a function of the tracked map file and not
// of anything a later edit could drift.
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
};

// One episode's observable planner output: the FULL order schedules, window by window.
struct Trace {
    std::vector<std::vector<std::vector<Act>>> schedules;   // [window][robot][slot]
    std::vector<std::vector<std::vector<Act>>> prefixes;    // [window][robot][slot]
    std::vector<std::vector<Act>> certified;                // [window][robot]
    std::vector<int> tiers;
    std::vector<int> first_assignment;
    LllgTelemetry final_tel;
    LllgOutcome final_outcome = LllgOutcome::kDisabled;
    long long accepted_seed_generation = -1;
    bool active = false;
};

Trace run_episode(const Fixture& fx, bool knob_on, int windows = kWindows) {
    Trace tr;
    const GridView grid = fx.grid();
    RuntimeParams params;
    params.small_lllg = knob_on;
    ControllerRuntime planner(grid, AgentSize{1.0f}, kRobots, params);
    tr.active = planner.small_lllg_active();

    std::vector<RobotState> actual = fx.robots;
    std::vector<int> accepted(static_cast<std::size_t>(kRobots), -1);

    for (int w = 0; w < windows; ++w) {
        SnapshotInputs in;
        in.rows = fx.map.rows;
        in.cols = fx.map.cols;
        in.map = fx.map.cells;
        in.simulation_tick = w * kDuration;
        in.action_duration = kDuration;
        for (int r = 0; r < kRobots; ++r) {
            in.actual.push_back(atlas::observe(actual[static_cast<std::size_t>(r)]));
        }
        in.planning_start = in.actual;
        in.tasks = fx.tasks;
        in.accepted_assignments = accepted;
        in.staged_head_actions.assign(static_cast<std::size_t>(kRobots), -1);
        const EpisodeSnapshot snap = atlas::build_snapshot(in);

        const AssignmentGeneration asg = planner.schedule(snap);
        accepted = asg.assignment();
        if (w == 0) tr.first_assignment = accepted;

        // Deadline::unlimited() ON PURPOSE. A wall-clock budget makes the action bytes a
        // function of the host's speed, and a golden that a busy machine can break is a
        // flake, not a proof. The deadline SEMANTICS get their own dedicated test below.
        const PlanGeneration pg = planner.plan(snap, asg, Deadline::unlimited(), kHorizon);

        tr.schedules.push_back(planner.order_schedules());
        tr.prefixes.push_back(planner.route_prefixes());
        tr.certified.push_back(pg.certified_actions());
        tr.tiers.push_back(planner.last_plan_tier());

        const std::vector<Act>& head = pg.certified_actions();
        for (int r = 0; r < kRobots; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            TubeState ts = actual[ri].to_tube_state();
            for (int t = 0; t < kDuration; ++t) ts = atlas::next_state(ts, head[ri], fx.map.cols);
            actual[ri] = RobotState::from_tube_state(ts, r, 0, 0, false);
        }
    }
    tr.final_tel = planner.last_lllg_telemetry();
    tr.final_outcome = planner.last_lllg_outcome();
    tr.accepted_seed_generation = planner.accepted_lllg_generation();
    return tr;
}

// Compare a trace's order schedules against the pinned pre-change bytes.
int golden_mismatches(const Trace& tr) {
    int bad = 0;
    std::size_t g = 0;
    for (int w = 0; w < kWindows; ++w) {
        for (int r = 0; r < kRobots; ++r) {
            const std::vector<Act>& row = tr.schedules[static_cast<std::size_t>(w)]
                                                      [static_cast<std::size_t>(r)];
            const int len = kOffGolden[g++];
            if (static_cast<int>(row.size()) != len) {
                ++bad;
                g += static_cast<std::size_t>(len);
                continue;
            }
            for (int s = 0; s < len; ++s) {
                if (atlas::to_int(row[static_cast<std::size_t>(s)]) !=
                    kOffGolden[g + static_cast<std::size_t>(s)]) {
                    ++bad;
                }
            }
            g += static_cast<std::size_t>(len);
        }
    }
    return bad;
}

// ---- 1. THE DEFAULT-OFF CONTRACT --------------------------------------------------

void the_unset_knob_reproduces_the_pre_change_bytes(const Fixture& fx) {
    const Trace off = run_episode(fx, /*knob_on=*/false);
    check(!off.active, "unset: the controller resolves inactive");
    check(golden_mismatches(off) == 0,
          "OFF PATH: every action byte equals the PRE-CHANGE golden");
    check(off.final_outcome == LllgOutcome::kDisabled,
          "unset: the outcome is kDisabled -- never a silently 'selected' nothing");
    check(off.final_tel.selected_slots == 0 && off.final_tel.published_slots == 0,
          "unset: the LLLG ledger is empty");
    check(off.accepted_seed_generation < 0, "unset: no accepted seed is ever minted");
}

void an_on_knob_on_an_unregistered_map_never_calls_the_planner(const Fixture& fx) {
    // The SAME fixture, one wall flipped in a cell no robot and no errand occupies, so the
    // episode is byte-for-byte the same problem -- and the map signature is not registered.
    Fixture impostor = fx;
    impostor.map.cells[1] ^= 1;   // r0c1: a wall in the maze's border region
    // The perturbed cell must not be one the fleet uses, or this test would be comparing
    // two different problems and calling the difference a gate.
    bool touched = false;
    for (const RobotState& s : impostor.robots) {
        if (s.cell() == 1) touched = true;
    }
    for (const TaskObservation& t : impostor.tasks) {
        for (const int c : t.ordered_locations) {
            if (c == 1) touched = true;
        }
    }
    check(!touched, "the impostor's flipped cell is neither a start nor an errand");

    const Trace on_unsupported = run_episode(impostor, /*knob_on=*/true);
    check(!on_unsupported.active, "on + unregistered map: active=0");
    check(golden_mismatches(on_unsupported) == 0,
          "on + unregistered map: the planner is NOT called -- the bytes are the golden");
    check(on_unsupported.final_tel.high_level_nodes_created == 0,
          "on + unregistered map: not one search node was built");
}

// ---- 2. ENGAGEMENT: the arm that WAS asked must actually do something ---------------

void an_active_arm_changes_the_plan_and_says_how(const Fixture& fx) {
    const Trace on = run_episode(fx, /*knob_on=*/true);
    check(on.active, "on + a registered signature: active=1");

    // ENGAGEMENT IS NOT A BANNER. Three counters, three different claims, and the KILL bar
    // of plan 11.2 lives on the third: a guidance that is built but never moves a candidate
    // is a mechanism that ran and did nothing.
    check(on.final_tel.high_level_nodes_created > 0, "the high-level search built nodes");
    check(on.final_tel.successors_certified > 0, "and certified successors");
    check(on.final_tel.guidance_paths > 0, "and built guidance paths");
    check(on.final_tel.selected_slots > 0, "and selected action slots");
    check(on.final_tel.published_slots == on.final_tel.selected_slots,
          "a published window publishes exactly what it selected");

    check(on.final_outcome == LllgOutcome::kSelected, "the last window's outcome is selected");
    check(on.final_tel.closes(), "the section-9 conservation laws hold on a real run");

    // A plan that equals the greedy rollout byte for byte has engaged NOTHING, whatever its
    // counters say. This is the difference between a mechanism and a decoration.
    check(golden_mismatches(on) > 0,
          "ACTIVE: the LLLG plan actually DIFFERS from the greedy rollout");
}

void the_active_arm_is_deterministic(const Fixture& fx) {
    const Trace a = run_episode(fx, /*knob_on=*/true);
    const Trace b = run_episode(fx, /*knob_on=*/true);
    bool same = true;
    for (int w = 0; w < kWindows; ++w) {
        for (int r = 0; r < kRobots; ++r) {
            if (a.schedules[static_cast<std::size_t>(w)][static_cast<std::size_t>(r)] !=
                b.schedules[static_cast<std::size_t>(w)][static_cast<std::size_t>(r)]) {
                same = false;
            }
        }
    }
    check(same, "two identical ON runs produce identical action bytes");
    check(a.final_tel.high_level_nodes_created == b.final_tel.high_level_nodes_created,
          "and identical counters -- no clock, no address, no rand reaches a key");
}

// ---- 3. THE PUBLISHED PLAN IS STILL THE EXECUTOR'S CONTRACT ------------------------

void the_published_plan_keeps_the_W_schedule_and_the_motion_prefix(const Fixture& fx) {
    const Trace on = run_episode(fx, /*knob_on=*/true);
    bool w_kept = true;
    bool prefix_ok = true;
    bool head_ok = true;
    for (int w = 0; w < kWindows; ++w) {
        const std::size_t wi = static_cast<std::size_t>(w);
        for (int r = 0; r < kRobots; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            const std::vector<Act>& sched = on.schedules[wi][ri];
            const std::vector<Act>& pref = on.prefixes[wi][ri];
            if (sched.size() != static_cast<std::size_t>(kHorizon)) w_kept = false;
            // The published schedule keeps the planned WAITS at their true slots; the
            // staged prefix carries MOTIONS ONLY and is that schedule with the waits
            // skipped. The two together are what let the executor order in time.
            std::vector<Act> motions;
            for (const Act a : sched) {
                if (atlas::is_motion(a)) motions.push_back(a);
            }
            if (pref != motions) prefix_ok = false;
            if (!sched.empty() && on.certified[wi][ri] != sched.front()) head_ok = false;
        }
    }
    check(w_kept, "every robot's schedule is the full horizon, waits included");
    check(prefix_ok, "the staged prefix is the schedule's MOTIONS, in order, waits skipped");
    check(head_ok, "the certified head is the schedule's first slot");
}

void every_published_vector_is_a_resolver_fixed_point(const Fixture& fx) {
    const Trace on = run_episode(fx, /*knob_on=*/true);
    const GridView grid = fx.grid();
    // Replay the fleet and re-certify each published head INDEPENDENTLY of the planner:
    // certify() is the ONLY safety authority, and an LLLG plan is not exempt from it.
    std::vector<RobotState> actual = fx.robots;
    bool fixed = true;
    for (int w = 0; w < kWindows; ++w) {
        std::vector<TubeState> prev;
        for (const RobotState& s : actual) prev.push_back(s.to_tube_state());
        const std::vector<Act>& head = on.certified[static_cast<std::size_t>(w)];
        const atlas::KernelResult res = atlas::resolve(grid, prev, head, AgentSize{1.0f});
        if (res.decided != head) fixed = false;
        for (int r = 0; r < kRobots; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            TubeState ts = prev[ri];
            for (int t = 0; t < kDuration; ++t) ts = atlas::next_state(ts, head[ri], fx.map.cols);
            actual[ri] = RobotState::from_tube_state(ts, r, 0, 0, false);
        }
    }
    check(fixed, "every published LLLG head vector is a resolver FIXED POINT");
}

void the_hold_ledger_closes_on_an_lllg_plan(const Fixture& fx) {
    const GridView grid = fx.grid();
    RuntimeParams params;
    params.small_lllg = true;
    ControllerRuntime planner(grid, AgentSize{1.0f}, kRobots, params);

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
    const EpisodeSnapshot snap = atlas::build_snapshot(in);
    const AssignmentGeneration asg = planner.schedule(snap);
    planner.plan(snap, asg, Deadline::unlimited(), kHorizon);

    // The law the [ATLAS:HOLD] line already publishes: moved + the four held_* buckets ==
    // every robot-step the joint layer decided. An LLLG window that reported motions but no
    // holds would silently zero the largest diagnostic in the planner's account.
    const atlas::PibtTelemetry& pt = planner.last_pibt_telemetry();
    const long long decided = pt.moved + pt.held_no_errand + pt.held_at_errand +
                              pt.held_contended + pt.held_no_better_cell;
    check(pt.steps > 0, "an LLLG plan reports the steps it produced (or it cannot publish)");
    check(decided == pt.steps * kRobots,
          "HOLD LEDGER: moved + the four held_* buckets == steps x robots");
    check(planner.last_plan_tier() == 1, "an LLLG window publishes at tier 1, like the rollout");
}

// ---- 4. THE SCHEDULER AND THE EXECUTOR ARE NOT THE KNOB'S BUSINESS -----------------

void the_knob_does_not_move_the_scheduler(const Fixture& fx) {
    const Trace off = run_episode(fx, /*knob_on=*/false, /*windows=*/1);
    const Trace on = run_episode(fx, /*knob_on=*/true, /*windows=*/1);
    check(off.first_assignment == on.first_assignment,
          "the same snapshot yields the same assignment with the knob on and off");
    check(off.tiers[0] == on.tiers[0] && off.tiers[0] == 1,
          "and the same publication tier -- the knob changes the PLAN, not the policy");
}

// ---- 5. THE DEADLINE, AND WHAT IT MAY NEVER TOUCH ----------------------------------

void an_expired_improve_tier_leaves_the_previous_generation_untouched(const Fixture& fx) {
    const GridView grid = fx.grid();
    RuntimeParams params;
    params.small_lllg = true;
    ControllerRuntime planner(grid, AgentSize{1.0f}, kRobots, params);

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
    const EpisodeSnapshot snap = atlas::build_snapshot(in);
    const AssignmentGeneration asg = planner.schedule(snap);

    // Window 1: a real plan is published and its seed accepted.
    const PlanGeneration first = planner.plan(snap, asg, Deadline::unlimited(), kHorizon);
    const long long accepted_gen = planner.accepted_lllg_generation();
    check(accepted_gen >= 0, "a PUBLISHED LLLG generation mints an accepted seed");
    check(first.certified_actions().size() == static_cast<std::size_t>(kRobots),
          "and a full fleet vector");

    // Window 2: the clock is already past the safe deadline. Tier::Improve is the LAST
    // tier, so may_start(Improve) is false here -- and nothing about the previously
    // accepted generation may change.
    long long clock = 1000;
    const Deadline spent = Deadline::create(0, 100, 10, [&clock] { return clock; });
    check(!spent.may_start(atlas::Tier::Improve), "PREMISE: Tier::Improve cannot start");
    const PlanGeneration second = planner.plan(snap, asg, spent, kHorizon);
    check(second.certified_actions() == first.certified_actions(),
          "an expired window republishes the PREVIOUS generation -- it does not invent one");
    check(planner.accepted_lllg_generation() == accepted_gen,
          "and the ACCEPTED SEED is untouched: a seed is minted only by a publication");
    check(planner.last_lllg_outcome() != LllgOutcome::kSelected,
          "and the window is not booked as an LLLG selection");
}

// ---- 6. THE PLANNER ENTRY POINT, DIRECTLY ------------------------------------------

SmallLllgRequest request_of(const Fixture& fx) {
    SmallLllgRequest req;
    req.generation_id = 7;
    req.states = fx.robots;
    req.goal_cell.assign(static_cast<std::size_t>(kRobots), -1);
    req.residual_digest.assign(static_cast<std::size_t>(kRobots), 0);
    for (int r = 0; r < kRobots; ++r) {
        req.goal_cell[static_cast<std::size_t>(r)] =
            fx.tasks[static_cast<std::size_t>(r)].ordered_locations[0];
        req.priority_order.push_back(r);
    }
    return req;
}

void an_expired_deadline_yields_no_plan_and_no_seed(const Fixture& fx) {
    const GridView grid = fx.grid();
    GoalDistance dist(grid);
    dist.begin_window(1000000);
    long long clock = 1000;
    const Deadline spent = Deadline::create(0, 100, 10, [&clock] { return clock; });

    const SmallLllgResult r =
        atlas::small_lllg_plan(request_of(fx), atlas::AcceptedLllgSeed{}, grid, AgentSize{1.0f},
                               SmallLllgProfile{}, atlas::PibtCaps{}, dist, spent);
    check(!r.complete, "an expired deadline produces NO complete plan");
    check(r.outcome == LllgOutcome::kDeadline, "and says so: outcome=deadline");
    check(r.next_seed.generation_id < 0,
          "and mints NO seed -- a plan nobody published is not evidence about the fleet");
    bool empty = true;
    for (const std::vector<Act>& row : r.plan.actions) {
        if (!row.empty()) empty = false;
    }
    check(empty, "and hands the controller an EMPTY plan, so continuity is the only path");
    check(r.plan.telemetry.steps == 0,
          "steps == 0: the controller's publication gate refuses it by construction");
}

void a_complete_plan_mints_a_seed_that_names_its_own_profile(const Fixture& fx) {
    const GridView grid = fx.grid();
    GoalDistance dist(grid);
    dist.begin_window(1000000);
    const SmallLllgProfile profile;
    const SmallLllgResult r =
        atlas::small_lllg_plan(request_of(fx), atlas::AcceptedLllgSeed{}, grid, AgentSize{1.0f},
                               profile, atlas::PibtCaps{}, dist, Deadline::unlimited());
    check(r.complete, "a live deadline on a registered map produces a complete plan");
    check(r.outcome == LllgOutcome::kSelected, "outcome=selected");
    check(r.next_seed.generation_id == 7, "the seed carries the generation it was planned for");
    check(r.next_seed.profile_hash == profile.hash(),
          "and its PROFILE -- a seed reused under a different profile is not the same plan");
    check(r.next_seed.valid(), "and it is internally consistent (one entry per robot, no holes)");
    check(r.next_seed.schedule.size() == static_cast<std::size_t>(kRobots),
          "one schedule per robot");
    check(r.tel.warm_start_causes[static_cast<std::size_t>(atlas::WarmStartCause::kNoAcceptedSource)]
              > 0,
          "the FIRST window has no accepted source, and books that cause by name");
    check(r.tel.closes(), "and the ledger closes");

    // The second call, warm-started from the first: the suffix is reused, by name.
    const SmallLllgResult r2 =
        atlas::small_lllg_plan(request_of(fx), r.next_seed, grid, AgentSize{1.0f}, profile,
                               atlas::PibtCaps{}, dist, Deadline::unlimited());
    check(r2.complete, "the warm-started window also plans");
    check(r2.tel.seed_slots_considered > 0, "and it CONSIDERED the accepted suffix");
    check(r2.tel.seed_slots_reused > 0, "and reused some of it");
    check(r2.tel.closes(), "and its ledger closes too");
}

// ---- 7. CONTINUITY IS NOT ENGAGEMENT -----------------------------------------------

void continuity_is_booked_as_continuity_and_never_as_a_slot() {
    LllgTelemetry tel;
    atlas::record_continuity(tel);
    check(tel.outcomes[static_cast<std::size_t>(LllgOutcome::kContinuity)] == 1,
          "a continuity window is booked kContinuity");
    check(tel.continuity_uses == 1, "and counted");
    check(tel.selected_slots == 0 && tel.published_slots == 0 &&
              tel.ingress_accepted_slots == 0,
          "and contributes ZERO action slots -- the fallback's plan is not LLLG's plan");
    check(tel.successors_selected == 0, "and zero selections");
    check(tel.closes(), "and the ledger still closes");
}

}  // namespace

int main() {
    Fixture fx;
    if (!fx.build("example_problems/maze.domain/maps/maze-32-32-2.map")) {
        std::fprintf(stderr, "lllg_planner: FAIL: maze-32-32-2.map not readable\n");
        return 1;
    }

    the_unset_knob_reproduces_the_pre_change_bytes(fx);
    an_on_knob_on_an_unregistered_map_never_calls_the_planner(fx);
    an_active_arm_changes_the_plan_and_says_how(fx);
    the_active_arm_is_deterministic(fx);
    the_published_plan_keeps_the_W_schedule_and_the_motion_prefix(fx);
    every_published_vector_is_a_resolver_fixed_point(fx);
    the_hold_ledger_closes_on_an_lllg_plan(fx);
    the_knob_does_not_move_the_scheduler(fx);
    an_expired_improve_tier_leaves_the_previous_generation_untouched(fx);
    an_expired_deadline_yields_no_plan_and_no_seed(fx);
    a_complete_plan_mints_a_seed_that_names_its_own_profile(fx);
    continuity_is_booked_as_continuity_and_never_as_a_slot();

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_planner: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("lllg_planner: OK (%d checks)\n", g_checks);
    return 0;
}
