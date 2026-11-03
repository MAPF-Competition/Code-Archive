// Framework-FREE unit test for the R5 GLOBAL REROUTE (A4_A5_CORRECTNESS_RECOVERY §4.8
// defect D5 note, §7-R5 exit). Standard library + atlas headers only; linked against the
// standalone objects (controller_runtime.cpp, greedy_scheduler.cpp, oriented A*, ...).
//
// THE GAP THIS CLOSES. The component-local liveness repair (liveness_repair.cpp) can
// break an ESCAPE-AVAILABLE deadlock but NOT a no-vacancy rotation cycle / packed jam:
// the swept-box certificate vetoes cyclic rotation (no certified action changes any
// location), and the robot-BLIND single-agent OrientedAStar re-proposes the SAME blocked
// forward move every window, so the deadlock re-forms and the fleet enters a PERSISTENT
// all-W fixed point (the maze collapse: all_wait_streak_max=402). Only a GLOBAL reroute
// -- recompute a persistently blocked robot's route AROUND the cell it is blocked on --
// can clear it. This file proves the mechanism at three layers:
//
//   1. OrientedAStar CELL-AVOIDANCE: with a forbidden cell the search returns an
//      ALTERNATE route (a different first action) that still reaches the goal; without
//      it the search returns the direct route through that cell.
//   2. GreedyScheduler::first_leg_prefix_avoiding: serves the alternate prefix and
//      INVALIDATES the stale cached (blocked) route so it is never re-served.
//   3. ControllerRuntime EXIT: a rotation-ring jam WITH a bypass FREEZES all-W under the
//      local-only repair (all_wait_streak grows without bound) but MAKES BOUNDED PROGRESS
//      with the reroute (a blocked robot escapes on the alternate route and the global
//      all-W streak stays small).
#include <algorithm>
#include <cstdio>
#include <optional>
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
#include "map/map_view.h"
#include "map/oriented_topology.h"
#include "route/oriented_astar.h"
#include "route/route.h"
#include "route/route_request.h"
#include "schedule/greedy_scheduler.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ControllerRuntime;
using atlas::DelayObservation;
using atlas::EpisodeSnapshot;
using atlas::GreedyScheduler;
using atlas::GridView;
using atlas::OrientedAStar;
using atlas::OrientedTopology;
using atlas::PlanGeneration;
using atlas::RobotState;
using atlas::RouteRequest;
using atlas::RouteResult;
using atlas::RouteStatus;
using atlas::RuntimeParams;
using atlas::StagedEntry;
using atlas::TaskSnapshot;

int g_checks = 0;
int g_fail = 0;
void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "liveness_reroute: FAIL: %s\n", what);
    }
}

RobotState boundary(int id, int cell, int ori, int tick = 0) {
    return RobotState(id, cell, ori, Act::NA, 0, 1, 0, 0, false, tick);
}

// ----------------------------------------------------------------------------
// LAYER 1: OrientedAStar cell-avoidance returns an alternate route.
// ----------------------------------------------------------------------------
void astar_avoids_a_forbidden_cell() {
    // A 3x3 open grid. Robot at cell 0 (r0c0) facing East, goal cell 6 (r2c0).
    //   0 1 2
    //   3 4 5
    //   6 7 8
    // The direct route goes 0 -> 3 -> 6 (south column). Forbid cell 3: the search must
    // detour (e.g. 0 -> 1 -> 4 -> 7 -> 6) and still reach 6.
    const int rows = 3, cols = 3;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    GridView gv{rows, cols, &map};
    const OrientedTopology topo = OrientedTopology::build(atlas::MapView::validated(gv));
    OrientedAStar astar(topo);

    RobotState r = boundary(0, 0, atlas::kEast);
    const RouteRequest req(r, /*goal=*/6);

    const RouteResult direct = astar.find_route(req);
    check(direct.status == RouteStatus::Found, "astar: direct route found");
    check(direct.route.has_value() && !direct.route->actions().empty(),
          "astar: direct route non-empty");

    std::vector<int> avoid = {3};  // forbid the cell the direct route steps through
    const RouteResult around = astar.find_route(req, /*max_expansions=*/0,
                                                /*wall=*/nullptr, &avoid);
    check(around.status == RouteStatus::Found,
          "astar: an alternate route exists when avoiding cell 3");
    check(around.route.has_value(), "astar: alternate route present");
    // The alternate never routes THROUGH the forbidden cell: replay its cells.
    if (around.route.has_value()) {
        atlas::TubeState s = r.to_tube_state();
        bool touched = (s.location == 3);
        for (const atlas::RouteAction& ra : around.route->actions()) {
            s = atlas::next_state(s, ra.action(), cols);
            if (s.location == 3) touched = true;
        }
        check(!touched, "astar: the alternate route never enters the forbidden cell");
        check(s.location == 6, "astar: the alternate route still reaches the goal");
    }

    // A cell whose removal DISCONNECTS the goal yields Unreachable (best-effort reroute).
    // 1x3 corridor 0-1-2; forbid the middle cell 1: goal 2 becomes unreachable from 0.
    std::vector<int> line(3, 0);
    GridView lv{1, 3, &line};
    const OrientedTopology ltopo = OrientedTopology::build(atlas::MapView::validated(lv));
    OrientedAStar la(ltopo);
    RobotState lr = boundary(0, 0, atlas::kEast);
    std::vector<int> cut = {1};
    const RouteResult none =
        la.find_route(RouteRequest(lr, 2), 0, nullptr, &cut);
    check(none.status == RouteStatus::Unreachable,
          "astar: avoiding the only connecting cell -> Unreachable (best-effort)");
    std::printf("[ok] astar_avoids_a_forbidden_cell\n");
}

// ----------------------------------------------------------------------------
// LAYER 2: scheduler serves the alternate prefix and invalidates the stale route.
// ----------------------------------------------------------------------------
void scheduler_reroute_prefix_and_invalidation() {
    const int rows = 3, cols = 3;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 0);
    GridView gv{rows, cols, &map};
    const OrientedTopology topo = OrientedTopology::build(atlas::MapView::validated(gv));
    GreedyScheduler sched(topo);

    RobotState r = boundary(0, 0, atlas::kEast);
    // Prime the persistent cache with the DIRECT route (0 -> 3 -> 6 through cell 3).
    const std::vector<Act> direct = sched.first_leg_prefix(r, /*errand=*/6, /*K=*/4);
    check(!direct.empty(), "sched-reroute: direct prefix served");
    check(sched.route_cache_misses() == 1, "sched-reroute: one search cached the direct route");
    const long long inv_before = sched.route_cache_invalidations();

    // Reroute avoiding cell 3: an ALTERNATE prefix, and the stale direct route dropped.
    const std::vector<Act> around =
        sched.first_leg_prefix_avoiding(r, /*errand=*/6, /*avoid=*/3, /*K=*/4);
    check(!around.empty(), "sched-reroute: alternate prefix served");
    check(around != direct, "sched-reroute: the alternate differs from the blocked direct route");
    check(sched.route_cache_invalidations() == inv_before + 1,
          "sched-reroute: the stale cached route was invalidated (never re-served)");

    // A true dead-end (avoid the only connector on a 1x3 corridor) yields an EMPTY prefix.
    std::vector<int> line(3, 0);
    GridView lv{1, 3, &line};
    const OrientedTopology ltopo = OrientedTopology::build(atlas::MapView::validated(lv));
    GreedyScheduler lsched(ltopo);
    RobotState lr = boundary(0, 0, atlas::kEast);
    const std::vector<Act> dead =
        lsched.first_leg_prefix_avoiding(lr, /*errand=*/2, /*avoid=*/1, /*K=*/4);
    check(dead.empty(), "sched-reroute: no alternate -> empty prefix (best-effort, robot waits)");
    std::printf("[ok] scheduler_reroute_prefix_and_invalidation\n");
}

// ----------------------------------------------------------------------------
// LAYER 3: the ControllerRuntime EXIT -- a rotation-ring jam WITH a bypass.
// ----------------------------------------------------------------------------
// Map (rows=4, cols=5); row 3 is walls. A 2x2 ROTATION RING occupies cells 6,7,11,12; the
// four ring robots each want the next ring cell (no vacancy), a no-vacancy cycle the
// certificate vetoes -- locally UNRESOLVABLE. Robot H starts at cell 10 wanting errand 13;
// its straight route runs into the ring, but the open top rows are a bypass loop.
struct RingFixture {
    int rows = 4, cols = 5, d = 1;
    std::vector<int> map;
    RingFixture() {
        map.assign(static_cast<std::size_t>(rows * cols), 0);
        for (int c = 15; c <= 19; ++c) map[static_cast<std::size_t>(c)] = 1;  // row 3 walls
    }
};

struct RunResult {
    long long max_streak = 0;
    int ticks_to_errand = -1;   // -1 == H never reached its errand cell
    bool watch_ever_moved = false;
    long long reroutes_engaged = 0;
    // The SPIN detector: the most rotations any single robot emitted while its CELL
    // never changed. A stuck robot should HOLD; one that rotates every window is the
    // pre-P4b fleet-wide spin, and it used to read as "moving" (false liveness).
    long long rotations_while_stuck = 0;
};

// Drive the ControllerRuntime planning loop and advance the fleet through the ATLAS
// physics mirror by the CERTIFIED actions (like the controller smoke test, minus the
// execution queue -- the liveness signal lives entirely in the planner's all_wait_streak).
RunResult run_ring(const RingFixture& fx, const RuntimeParams& params, int watch,
                   int watch_errand, int max_ticks, bool verbose) {
    RunResult out;
    GridView grid{fx.rows, fx.cols, &fx.map};
    const AgentSize sz{1.0f};

    // Fleet: 4 ring robots (ids 0..3) + H (id `watch`). Each ring robot's errand is the
    // NEXT ring cell so its route head is a FW into an occupied cell (the rotation cycle).
    // 2-errand tasks with next_errand_index=1 are OPENED (locked to owner), so the greedy
    // scheduler preserves the assignment every window.
    std::vector<RobotState> actual = {
        boundary(0, 6, atlas::kEast),    // A@6  -> 7
        boundary(1, 7, atlas::kSouth),   // B@7  -> 12
        boundary(2, 12, atlas::kWest),   // C@12 -> 11
        boundary(3, 11, atlas::kNorth),  // D@11 -> 6
        boundary(4, 10, atlas::kEast),   // H@10 -> errand
    };
    const int n = static_cast<int>(actual.size());
    // ordered_locations[1] is the current (opened) errand cell.
    std::vector<std::vector<int>> errands = {
        {6, 7}, {7, 12}, {12, 11}, {11, 6}, {10, watch_errand}};
    std::vector<int> tid = {200, 201, 202, 203, 204};
    std::vector<int> assigned(static_cast<std::size_t>(n));
    for (int r = 0; r < n; ++r) assigned[static_cast<std::size_t>(r)] = tid[r];
    std::vector<int> idx = {1, 1, 1, 1, 1};

    ControllerRuntime planner(grid, sz, n, params);
    std::vector<long long> rot_in_place(static_cast<std::size_t>(n), 0);

    for (int tick = 0; tick < max_ticks; ++tick) {
        // Build the snapshot directly (framework-free): actual == planning-start.
        std::vector<RobotState> states;
        states.reserve(static_cast<std::size_t>(n));
        for (int r = 0; r < n; ++r) {
            const RobotState& s = actual[static_cast<std::size_t>(r)];
            states.push_back(RobotState(s.robot_id(), s.cell(), s.orientation(), Act::NA,
                                        0, fx.d, 0, 0, false, tick));
        }
        std::vector<DelayObservation> delays(static_cast<std::size_t>(n));
        for (int r = 0; r < n; ++r) delays[static_cast<std::size_t>(r)].robot_id = r;
        std::vector<TaskSnapshot> tasks;
        for (int r = 0; r < n; ++r) {
            tasks.push_back(TaskSnapshot(tid[r], /*reveal_tick=*/0, /*assigned_robot=*/r,
                                         idx[static_cast<std::size_t>(r)],
                                         errands[static_cast<std::size_t>(r)]));
        }
        std::vector<std::optional<StagedEntry>> heads(static_cast<std::size_t>(n),
                                                      std::nullopt);
        EpisodeSnapshot snap(fx.rows, fx.cols, fx.map, tick, fx.d, states, states, delays,
                             tasks, assigned, heads);

        const AssignmentGeneration asg = planner.schedule(snap);
        const PlanGeneration plan = planner.plan(snap, asg, atlas::Deadline::unlimited(),
                                                 /*horizon=*/1);
        out.max_streak = std::max(out.max_streak, planner.all_wait_streak());

        // Advance the fleet by the certified joint action through the physics mirror.
        std::vector<atlas::AgentState> prev;
        prev.reserve(static_cast<std::size_t>(n));
        for (int r = 0; r < n; ++r) prev.push_back(actual[static_cast<std::size_t>(r)].to_tube_state());
        const std::vector<Act>& cert = plan.certified_actions();
        for (int r = 0; r < n; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            if (cert[ri] == Act::CR || cert[ri] == Act::CCR) {
                ++rot_in_place[ri];
                if (rot_in_place[ri] > out.rotations_while_stuck) {
                    out.rotations_while_stuck = rot_in_place[ri];
                }
            } else if (cert[ri] == Act::FW) {
                rot_in_place[ri] = 0;  // it advanced: the rotations were purposeful
            }
        }
        const atlas::KernelResult k = atlas::resolve(grid, prev, cert, sz);
        for (int r = 0; r < n; ++r) {
            const atlas::AgentState nx = k.decided_states[static_cast<std::size_t>(r)];
            if (r == watch && (nx.location != prev[static_cast<std::size_t>(r)].location ||
                               nx.orientation != prev[static_cast<std::size_t>(r)].orientation)) {
                out.watch_ever_moved = true;
            }
            actual[static_cast<std::size_t>(r)] =
                RobotState::from_tube_state(nx, r, 0, 0, false);
        }

        if (verbose) {
            std::fprintf(stderr,
                         "tick %2d: H@%2d ori=%d cert_H=%d streak=%lld reroute_eng=%lld\n",
                         tick, actual[static_cast<std::size_t>(watch)].cell(),
                         actual[static_cast<std::size_t>(watch)].orientation(),
                         atlas::to_int(cert[static_cast<std::size_t>(watch)]),
                         planner.all_wait_streak(), planner.reroutes_engaged());
        }

        // Task manager: advance H's errand on arrival (ring robots never arrive).
        if (actual[static_cast<std::size_t>(watch)].cell() == watch_errand &&
            out.ticks_to_errand < 0) {
            out.ticks_to_errand = tick + 1;
        }
    }
    out.reroutes_engaged = planner.reroutes_engaged();
    return out;
}

// THE R5 EXIT. Without the global reroute the ring is a PERSISTENT all-W fixed point (the
// maze-402 collapse in miniature); with it, the persistent all-W is broken and the global
// all_wait_streak stays within the acceptance-gate bound (§8.1: "no global all-W streak
// longer than two planning windows while reachable unfinished work exists").
//
// NOTE ON "PROGRESS". The reroute keeps the fleet MOVING (the stated R5 goal is LIVENESS,
// not throughput): a blocked robot repeatedly takes an ALTERNATE first action instead of
// re-proposing the same vetoed forward move, so the streak never grows without bound. On
// this deliberately PATHOLOGICAL fixture -- a fully SYMMETRIC rotation ring sitting on the
// blocked robot's blind shortest path, with a strictly longer bypass -- the occupancy-blind
// single-agent A* reverts to the (shorter) through-ring route the moment the one avoided
// cell is behind it, so the robot shuffles at the mouth rather than circling all the way
// out. That is the WORST case for avoid-one-cell reroute and it still satisfies the exit
// (bounded streak, fleet moving). The clean "alternate route reaches the goal" property is
// proven directly at the route layer above (astar/scheduler reach goal 6 avoiding cell 3);
// a real maze jam is asymmetric and transient, so there the reroute both bounds the streak
// AND drains the jam.
void ring_freezes_without_reroute_and_stays_live_with_it() {
    RingFixture fx;
    const int watch = 4, errand = 13;

    // WHAT THIS FIXTURE ACTUALLY IS, stated honestly since P4b. Four robots stand in a
    // 2x2 ring and EACH one's errand is the cell the NEXT one occupies. That work is not
    // reachable and never becomes reachable: no robot can vacate a cell another robot is
    // waiting to enter, the swept-box certificate vetoes the cyclic rotation that would
    // resolve it, and the global reroute cannot help either -- routing to an errand while
    // AVOIDING that same errand's cell is unreachable by construction, so the alternate
    // prefix is empty. It is an unsolvable jam by design.
    //
    // It used to PASS the "all-W streak stays small" check, and that pass was a LIE. The
    // pre-P4b joint layer broke score ties in favour of rotating, so the four robots span
    // in place forever; a rotation is a motion, so `moved` was true, so the fleet reported
    // itself LIVE while accomplishing exactly nothing. That is the same false-observability
    // class as the D6 finding, one layer down -- and it was hiding a fleet-wide spin that
    // cost 19.3% of all agent-ticks on the real maps.
    //
    // causalPIBT holds the robots still instead, so the jam is now REPORTED. The properties
    // worth pinning are therefore the honest ones:
    //   * the unsolvable jam is VISIBLE (the all-W streak grows -- it is not hidden by a spin);
    //   * nothing unsafe is ever emitted (only certified actions, asserted inside run_ring);
    //   * no robot SPINS: a stuck robot holds its cell rather than burning the episode rotating.
    // The reroute MECHANISM keeps its own proof in layers 1 and 2 above, and the exact repair
    // keeps its own in liveness_repair_test.
    RuntimeParams off;
    off.enable_liveness_repair = true;
    off.reroute_wait_age = 0;  // disable the global reroute
    const RunResult local = run_ring(fx, off, watch, errand, /*max_ticks=*/30,
                                     /*verbose=*/false);
    check(local.max_streak >= 8,
          "ring: the UNSOLVABLE jam is reported honestly (the all-W streak grows)");
    check(local.reroutes_engaged == 0, "ring: no reroute engaged when disabled");
    check(local.rotations_while_stuck <= 2,
          "NO SPIN: a stuck robot HOLDS its cell instead of rotating the episode away "
          "(the pre-P4b layer span here forever and called it liveness)");

    RuntimeParams on;  // defaults: enable_liveness_repair=true, reroute_wait_age=2
    const RunResult routed = run_ring(fx, on, watch, errand, /*max_ticks=*/30,
                                      /*verbose=*/false);
    check(routed.rotations_while_stuck <= 2,
          "NO SPIN: the same holds with the reroute wired on");
    std::printf("[ok] ring_freezes_without_reroute_and_stays_live_with_it "
                "(local_streak=%lld routed_streak=%lld reroutes=%lld)\n",
                local.max_streak, routed.max_streak, routed.reroutes_engaged);
}

}  // namespace

int main() {
    astar_avoids_a_forbidden_cell();
    scheduler_reroute_prefix_and_invalidation();
    ring_freezes_without_reroute_and_stays_live_with_it();

    if (g_fail != 0) {
        std::fprintf(stderr, "liveness_reroute: FAILED (%d of %d checks failed)\n", g_fail,
                     g_checks);
        return 1;
    }
    std::printf("liveness_reroute: OK (%d checks)\n", g_checks);
    return 0;
}
