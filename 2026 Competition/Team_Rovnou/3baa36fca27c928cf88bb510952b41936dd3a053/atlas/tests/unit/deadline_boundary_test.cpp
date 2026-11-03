// R2 unit guard -- the deadline is honoured at EVERY planning boundary and the
// route supply is bounded and cached (defect D2; recovery A4_A5_CORRECTNESS_RECOVERY
// §2.5 "Time is score", §4.5 "Deadline service levels", §4.6 "Bounded route supply",
// finding 5). Framework-FREE: compiles with -I<atlas> only. No ../inc, no boost, no
// ../src -- Atlas-owned fixtures throughout. The clock is INJECTED (a ClockFn), so
// this suite is fully deterministic and never sleeps on a wall clock.
//
// It pins the R2 boundary contract that the deadline_service_test (which pins the
// Deadline arithmetic) and scheduler_legality_test (which pins legality) do not:
//   * A* honours the wall at RECONSTRUCTION, not only at expansion: a search that
//     already found the goal but whose deadline expired returns Deadline (no
//     unbounded reconstruction/replay work unit runs past the deadline);
//   * the greedy scheduler is COMPONENT-AWARE: a bounded candidate cap is spent only
//     on tasks reachable from the robot's component, so a nearer-by-Manhattan but
//     walled-off task never crowds out a reachable one (the maze cap regression);
//   * the persistent RouteCache is WIRED into the scheduler: a repeated query is a
//     HIT (no re-search), and the hit/miss counters are exposed;
//   * the cache KEY is SAFE: a committed mid-action robot never reuses a boundary
//     robot's route for the same (cell, orientation, goal);
//   * busy-after-deadline is ZERO: an already-expired deadline does no A* work at all;
//     a moving clock that expires mid-selection stops the exact-route loop bounded;
//   * the candidate cap is a real gated knob (unset default / small / all): the number
//     of exact routes performed respects the configured cap;
//   * ControllerRuntime::plan does not begin the fleet CERTIFICATE after the deadline:
//     it returns Tier 0 continuity (a safe all-wait floor / the last plan) with no new
//     route work, and produces a useful Tier 1 plan within one ample window.
#include <climits>
#include <cstdio>
#include <optional>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/episode_snapshot.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "core/task.h"
#include "geom/box_motion.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "map/map_view.h"
#include "map/oriented_topology.h"
#include "route/oriented_astar.h"
#include "route/route.h"
#include "route/route_cache.h"
#include "route/route_request.h"
#include "runtime/deadline.h"
#include "schedule/greedy_scheduler.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ClockFn;
using atlas::ControllerRuntime;
using atlas::Deadline;
using atlas::EpisodeSnapshot;
using atlas::GreedyScheduler;
using atlas::GridView;
using atlas::LegEstimate;
using atlas::OrientedAStar;
using atlas::OrientedTopology;
using atlas::PlanGeneration;
using atlas::RobotObservation;
using atlas::RobotState;
using atlas::Route;
using atlas::RouteCache;
using atlas::RouteKey;
using atlas::RouteRequest;
using atlas::RouteResult;
using atlas::RouteStatus;
using atlas::RuntimeParams;
using atlas::SchedulerParams;
using atlas::SnapshotInputs;
using atlas::TaskObservation;
using atlas::TaskSnapshot;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "deadline_boundary: FAIL: %s\n", what);
    }
}

OrientedTopology build_topo(int rows, int cols, const std::vector<int>& map) {
    return OrientedTopology::build(atlas::MapView::validated(rows, cols, map));
}

RobotState boundary_robot(int id, int cell, int ori, int d) {
    return RobotState(id, cell, ori, Act::NA, 0, d, 0, 0, false, 0);
}
RobotState committed_robot(int id, int cell, int ori, Act a, int count, int d) {
    return RobotState(id, cell, ori, a, count, d, 0, 0, false, 0);
}
TaskSnapshot task(int id, int assigned, int next_idx, std::vector<int> locs) {
    return TaskSnapshot(id, /*reveal_tick=*/0, assigned, next_idx, std::move(locs));
}

// An already-expired deadline: the injected clock sits far past the safe deadline.
Deadline expired_deadline() {
    return Deadline::create(0, 100, 5, ClockFn([] { return 1000000LL; }));
}
// A deadline that never expires for this suite's purposes.
Deadline ample_deadline() { return Deadline::unlimited(); }

// A clock that advances by `step` ticks on each read: it simulates wall time being
// consumed as work is done, so the deadline can expire mid-phase deterministically.
struct AdvancingClock {
    long long tick = 0;
    long long step = 0;
    ClockFn fn() {
        return [this]() {
            const long long v = tick;
            tick += step;
            return v;
        };
    }
};

// ---- A* honours the wall at RECONSTRUCTION, not only expansion -----------------

void astar_reconstruction_honours_deadline() {
    const std::vector<int> map(5, 0);  // 1x5 open corridor, cells 0..4
    const OrientedTopology t = build_topo(1, 5, map);
    const OrientedAStar planner(t);
    const int d = 3;
    const RobotState robot = boundary_robot(0, 0, atlas::kEast, d);
    const RouteRequest req(robot, 4);

    // Control: no wall -> the goal is Found (fewer than 256 expansions, so the
    // expansion-loop poll never fires; this isolates the reconstruction boundary).
    const RouteResult found = planner.find_route(req, /*max_expansions=*/0, nullptr);
    check(found.status == RouteStatus::Found, "recon: no-wall search Found");
    check(found.stats.expansions < 256, "recon: fixture stays under the expansion poll");

    // With an ALREADY-expired wall the search must NOT START AT ALL (owner 2nd
    // review finding 3): no full-map allocation, no expansion, no reconstruction.
    // A work unit must not BEGIN past the deadline -- fail-closed at entry.
    const Deadline wall = expired_deadline();
    const RouteResult stopped = planner.find_route(req, /*max_expansions=*/0, &wall);
    check(stopped.status == RouteStatus::Deadline,
          "entry: already-expired wall returns Deadline");
    check(!stopped.route.has_value(),
          "entry: no route object returned on an already-expired wall");
    check(stopped.stats.expansions == 0 && stopped.stats.generated == 0,
          "entry: already-expired wall performs ZERO search work");

    // The RECONSTRUCTION boundary proper needs a wall that is alive at entry and
    // expires while the expansion loop runs: an advancing injected clock consumes
    // ticks per read, so the entry check passes (first read) and the reconstruction
    // check trips (a later read past the safe deadline). The fixture stays under the
    // 256-expansion poll, isolating the reconstruction boundary.
    AdvancingClock mid;
    mid.tick = 0;
    mid.step = 1000;  // entry read = 0 (alive); any later read = expired
    const Deadline mid_wall = Deadline::create(0, 100, 5, mid.fn());
    const RouteResult recon = planner.find_route(req, /*max_expansions=*/0, &mid_wall);
    check(recon.status == RouteStatus::Deadline,
          "recon: wall expiring mid-search stops at the reconstruction boundary");
    check(!recon.route.has_value(),
          "recon: no route object returned when the reconstruction boundary trips");
    check(recon.stats.expansions > 0,
          "recon: the search genuinely ran before the boundary tripped");
}

// ---- component-aware bounded top-K: reachable beats nearer-but-walled ----------

void component_filter_protects_the_cap() {
    // 1x7 corridor split by a wall at cell 3: component A={0,1,2}, B={4,5,6}.
    const std::vector<int> map = {0, 0, 0, 1, 0, 0, 0};
    const OrientedTopology t = build_topo(1, 7, map);
    const int d = 3;

    // Robot at cell 2 in component A. Two tasks at EQUAL Manhattan distance (2):
    //   task 10 at cell 4 -- component B, UNREACHABLE, LOWER id (sorts first);
    //   task 20 at cell 0 -- component A, REACHABLE, higher id.
    // With cap=1 and NO component filter, the nearest-by-(lb,id) candidate is the
    // unreachable task 10, the budget is spent, and the robot gets -1. The component
    // filter drops task 10 before ranking, so cap=1 still finds reachable task 20.
    std::vector<RobotState> robots = {boundary_robot(0, 2, atlas::kWest, d)};
    std::vector<TaskSnapshot> tasks = {task(10, -1, 0, {4}), task(20, -1, 0, {0})};
    std::vector<int> current = {-1};

    SchedulerParams p;
    p.candidate_cap = 1;  // the tightest possible bound
    const GreedyScheduler sched(t, p);
    const std::vector<int> out = sched.assign(robots, current, tasks);
    check(out.size() == 1, "component: length");
    check(out[0] == 20,
          "component: cap=1 assigns the reachable task, not the nearer walled one");
}

// ---- the RouteCache is wired into the scheduler --------------------------------

void route_cache_is_wired() {
    const std::vector<int> map(9, 0);  // 3x3 open
    const OrientedTopology t = build_topo(3, 3, map);
    const int d = 3;
    SchedulerParams p;
    p.candidate_cap = 8;
    const GreedyScheduler sched(t, p);

    const RobotState robot = boundary_robot(0, 0, atlas::kEast, d);
    check(sched.route_cache_hits() == 0 && sched.route_cache_misses() == 0,
          "cache: fresh scheduler has no hits or misses");

    const LegEstimate first = sched.first_leg_cost(robot, 8);
    check(first.reachable, "cache: first query reachable");
    check(sched.route_cache_misses() == 1, "cache: first query is a miss (a search)");
    check(sched.route_cache_hits() == 0, "cache: no hit on the first query");
    check(sched.astar_expansions() >= 1, "cache: the miss ran a real A* search");

    const LegEstimate second = sched.first_leg_cost(robot, 8);
    check(second.reachable && second.cost == first.cost,
          "cache: second query returns the identical cost");
    check(sched.route_cache_misses() == 1, "cache: second query does NOT re-search");
    check(sched.route_cache_hits() == 1, "cache: second query is a hit");

    // The head shares the same cache entry (no extra miss) and drives the route.
    const std::optional<Act> head = sched.first_leg_head(robot, 8, nullptr);
    check(head.has_value(), "cache: an in-progress route exposes a head action");
    check(sched.route_cache_misses() == 1, "cache: the head reuses the cached route");
    check(sched.route_cache_hits() == 2, "cache: the head query is another hit");
}

// ---- the cache key is SAFE: committed state is part of the identity ------------

void cache_key_is_safe_for_committed_state() {
    const std::vector<int> map(5, 0);  // 1x5 open corridor
    const OrientedTopology t = build_topo(1, 5, map);
    const int d = 3;
    const GreedyScheduler sched(t);

    // A boundary robot and a committed-FW robot at the SAME cell/orientation/goal.
    // Their routes differ (the committed robot's suffix starts one cell ahead), so
    // they MUST occupy distinct cache slots -- two misses, never a false reuse.
    const RobotState at_boundary = boundary_robot(0, 0, atlas::kEast, d);
    const RobotState mid_action =
        committed_robot(0, 0, atlas::kEast, Act::FW, 1, d);

    const LegEstimate b = sched.first_leg_cost(at_boundary, 4);
    const LegEstimate c = sched.first_leg_cost(mid_action, 4);
    check(b.reachable && c.reachable, "safekey: both reachable");
    check(b.cost == 12, "safekey: boundary robot suffix cost 12");
    check(c.cost == 9, "safekey: committed robot suffix cost 9 (post-commit boundary)");
    check(b.cost != c.cost, "safekey: committed and boundary costs differ");
    check(sched.route_cache_misses() == 2,
          "safekey: committed and boundary are distinct cache keys (two misses)");
    check(sched.route_cache_hits() == 0,
          "safekey: the committed robot never reuses the boundary route");

    // The RouteKey factories make the distinction explicit.
    const RouteKey kb = RouteKey::from_state(at_boundary, 4);
    const RouteKey kc = RouteKey::from_state(mid_action, 4);
    check(!(kb == kc), "safekey: from_state keys differ by committed state");
    check(RouteKey::boundary(0, atlas::kEast, 4) == kb,
          "safekey: a boundary robot's key equals the boundary factory key");
}

// ---- busy-after-deadline is ZERO: an expired deadline does no A* work -----------

void expired_deadline_does_no_work() {
    const std::vector<int> map(9, 0);  // 3x3 open
    const OrientedTopology t = build_topo(3, 3, map);
    const int d = 3;
    const GreedyScheduler sched(t);

    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, d),
                                      boundary_robot(1, 8, atlas::kWest, d)};
    std::vector<TaskSnapshot> tasks = {task(10, -1, 0, {4}), task(11, -1, 0, {6})};
    std::vector<int> current = {-1, -1};

    const Deadline expired = expired_deadline();
    const std::vector<int> out = sched.assign(robots, current, tasks, expired);
    check(out.size() == 2, "busy0: length preserved under an expired deadline");
    bool any = false;
    for (int v : out) {
        if (v != -1) any = true;
    }
    check(!any, "busy0: an expired deadline assigns nothing");
    check(sched.route_cache_misses() == 0,
          "busy0: NO A* search runs after the deadline (busy-after-deadline == 0)");
    check(sched.candidates_evaluated() == 0,
          "busy0: NO candidate is exact-routed after the deadline");
}

// ---- a moving clock that expires mid-selection stops bounded --------------------

void moving_clock_stops_mid_selection() {
    const std::vector<int> map(36, 0);  // 6x6 open: every cell one component
    const OrientedTopology t = build_topo(6, 6, map);
    const int d = 3;
    SchedulerParams p;
    p.candidate_cap = 0;  // no per-robot bound: only the deadline stops the loop
    const GreedyScheduler sched(t, p);

    // Many free robots and many reachable tasks: an unlimited deadline would exact-
    // route a lot; a clock that advances every read expires the deadline mid-loop.
    std::vector<RobotState> robots;
    for (int r = 0; r < 6; ++r) {
        robots.push_back(boundary_robot(r, r, atlas::kEast, d));
    }
    std::vector<TaskSnapshot> tasks;
    for (int q = 0; q < 12; ++q) tasks.push_back(task(100 + q, -1, 0, {35 - q}));
    std::vector<int> current(6, -1);

    // usable budget 90ms; the clock jumps 20ms per read, so the deadline trips after a
    // handful of expired()/route polls -- long before all 6*12 candidates are routed.
    AdvancingClock clk;
    clk.step = 20;
    const Deadline moving = Deadline::create(0, 100, 10, clk.fn());

    const std::vector<int> out = sched.assign(robots, current, tasks, moving);
    check(out.size() == 6, "moving: length preserved");
    // The returned vector is still legal (no duplicate task id, all revealed).
    const atlas::OwnershipLedger ledger =
        atlas::OwnershipLedger::reconstruct(6, current, tasks);
    check(sched.validate_schedule(out, tasks, ledger),
          "moving: a deadline-cut schedule is still legal");
    // Bounded work: far fewer exact routes than the 6*12 unbounded worst case.
    check(sched.candidates_evaluated() < 6 * 12,
          "moving: the exact-route loop stopped bounded at the deadline");
    check(moving.expired(), "moving: the clock is past the deadline after the call");
}

// ---- the candidate cap is a real gated knob (unset / small / all) --------------

void candidate_cap_is_a_gated_knob() {
    const std::vector<int> map(25, 0);  // 5x5 open, one component
    const OrientedTopology t = build_topo(5, 5, map);
    const int d = 3;

    // One robot, three reachable tasks. The number of exact routes (== cache misses,
    // since each distinct task is a fresh key) must respect the configured cap.
    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, d)};
    std::vector<TaskSnapshot> tasks = {task(10, -1, 0, {24}), task(11, -1, 0, {12}),
                                       task(12, -1, 0, {6})};
    std::vector<int> current = {-1};

    // cap = 1 (on): only the single nearest candidate is exact-routed.
    {
        SchedulerParams p;
        p.candidate_cap = 1;
        const GreedyScheduler sched(t, p);
        const std::vector<int> out = sched.assign(robots, current, tasks);
        check(sched.route_cache_misses() == 1, "knob: cap=1 exact-routes one candidate");
        int assigned = 0;
        for (int v : out) {
            if (v != -1) ++assigned;
        }
        check(assigned == 1, "knob: cap=1 still assigns the robot");
    }
    // cap = 0 (off / all): every reachable candidate is exact-routed.
    {
        SchedulerParams p;
        p.candidate_cap = 0;
        const GreedyScheduler sched(t, p);
        (void)sched.assign(robots, current, tasks);
        check(sched.route_cache_misses() == 3, "knob: cap=0 exact-routes all three");
    }
    // unset (the struct default) is a documented, bounded value, not zero/unbounded.
    {
        const SchedulerParams def;
        check(def.candidate_cap == 8,
              "knob: the unset default candidate_cap is the documented 8");
    }
    // The runtime-level knob and its per-map default hook exist and are bounded.
    {
        const RuntimeParams rp;
        check(rp.candidate_cap == 8, "knob: RuntimeParams default candidate_cap is 8");
        check(atlas::default_candidate_cap(32, 32, 800) > 0,
              "knob: the per-map candidate-cap hook returns a bounded value");
    }
}

// ---- ControllerRuntime::plan honours the CERTIFICATE boundary and Tier 0/1 -----

RobotObservation obs_of(const RobotState& s) { return atlas::observe(s); }

EpisodeSnapshot one_robot_snapshot(const std::vector<int>& map, int rows, int cols,
                                   const RobotState& robot,
                                   const std::vector<TaskObservation>& tasks,
                                   int d) {
    SnapshotInputs in;
    in.rows = rows;
    in.cols = cols;
    in.map = map;
    in.simulation_tick = 0;
    in.action_duration = d;
    in.actual.push_back(obs_of(robot));
    in.planning_start = in.actual;
    in.tasks = tasks;
    in.accepted_assignments.assign(1, -1);
    in.staged_head_actions.assign(1, -1);
    return atlas::build_snapshot(in);
}

void plan_honours_certificate_boundary_and_tiers() {
    const std::vector<int> map(5, 0);  // 1x5 open corridor
    const int rows = 1, cols = 5, d = 3;
    const RobotState robot = boundary_robot(0, 0, atlas::kEast, d);
    TaskObservation t;
    t.task_id = 100;
    t.ordered_locations = {4};
    const std::vector<TaskObservation> tasks = {t};

    GridView grid{rows, cols, &map};
    const AgentSize agent_size{1.0f};

    // (A) A useful Tier 1 plan is produced within one ample window.
    {
        std::vector<int> mmap = map;  // stable storage for the GridView
        GridView g{rows, cols, &mmap};
        ControllerRuntime runtime(g, agent_size, 1);
        const EpisodeSnapshot snap =
            one_robot_snapshot(mmap, rows, cols, robot, tasks, d);
        const AssignmentGeneration asg = runtime.schedule(snap, ample_deadline());
        check(asg.assignment()[0] == 100, "plan: robot assigned within the window");
        const PlanGeneration pg = runtime.plan(snap, asg, ample_deadline());
        check(atlas::is_motion(pg.certified_actions()[0]),
              "plan: an ample window yields a useful (motion) first plan");
        check(runtime.last_plan_tier() >= 1,
              "plan: an ample window reaches the certified tier (Tier 1)");
    }

    // (B) An expired deadline does NOT begin the certificate: Tier 0 continuity
    //     (a safe all-wait floor) with no new route work -- busy-after-deadline == 0.
    {
        std::vector<int> mmap = map;
        GridView g{rows, cols, &mmap};
        ControllerRuntime runtime(g, agent_size, 1);
        const EpisodeSnapshot snap =
            one_robot_snapshot(mmap, rows, cols, robot, tasks, d);
        const AssignmentGeneration asg = runtime.schedule(snap, ample_deadline());
        const long long misses_before = runtime.route_cache_misses();
        const PlanGeneration pg = runtime.plan(snap, asg, expired_deadline());
        check(pg.certified_actions()[0] == Act::W,
              "plan: an expired deadline returns Tier 0 continuity (all wait)");
        check(runtime.last_plan_tier() == 0,
              "plan: the certificate tier is NOT reached after the deadline");
        check(runtime.route_cache_misses() == misses_before,
              "plan: no new A* route work runs after the deadline");
    }
}

}  // namespace

// ---- the candidate-BUILD scan itself is deadline-bounded (finding 3) -----------

void candidate_scan_is_deadline_bounded() {
    // 1x64 open corridor; 4096 available tasks (cells cycle over 1..62), one free
    // robot at cell 0. The scan over ALL available tasks used to run with NO
    // in-loop poll: with a wall alive at the robot's allocation boundary but
    // expired on the very next clock read, the whole 4096-task candidate vector
    // was still built (unbounded work on huge task pools -- the iron-mini
    // busy_after_deadline=38 mechanism). The bound: the scan polls every 1024
    // candidates, so at most one poll window is touched before the cut, and the
    // robot fail-closes to -1 (the locks-only vector stays legal).
    const int cols = 64;
    std::vector<int> map(static_cast<std::size_t>(cols), 0);
    const OrientedTopology t = build_topo(1, cols, map);
    const int d = 3;
    std::vector<RobotState> robots = {boundary_robot(0, 0, atlas::kEast, d)};
    std::vector<TaskSnapshot> tasks;
    tasks.reserve(4096);
    for (int i = 0; i < 4096; ++i) {
        tasks.push_back(task(1000 + i, -1, 0, {1 + (i % 62)}));
    }
    std::vector<int> current = {-1};

    AdvancingClock clk;
    clk.tick = 0;
    clk.step = 1000;  // allocation-boundary read alive; any later read expired
    const Deadline wall = Deadline::create(0, 100, 5, clk.fn());

    SchedulerParams p;
    const GreedyScheduler sched(t, p);
    const std::vector<int> out = sched.assign(robots, current, tasks, wall);
    check(out == (std::vector<int>{-1}),
          "scan: deadline-cut robot fail-closes to -1 (legal locks-only vector)");
    check(sched.candidates_scanned() <= 1024 + 64,
          "scan: candidate build stops within one poll window of the deadline");
}

int main() {
    astar_reconstruction_honours_deadline();
    candidate_scan_is_deadline_bounded();
    component_filter_protects_the_cap();
    route_cache_is_wired();
    cache_key_is_safe_for_committed_state();
    expired_deadline_does_no_work();
    moving_clock_stops_mid_selection();
    candidate_cap_is_a_gated_knob();
    plan_honours_certificate_boundary_and_tiers();

    if (g_fail != 0) {
        std::fprintf(stderr, "deadline_boundary: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("deadline_boundary: OK (%d checks)\n", g_checks);
    return 0;
}
