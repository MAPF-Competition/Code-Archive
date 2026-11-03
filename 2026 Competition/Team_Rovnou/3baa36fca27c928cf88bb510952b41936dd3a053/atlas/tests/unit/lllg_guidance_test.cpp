// P2 RED -- SOFT RESERVATIONS + LOCAL GUIDANCE (plan node P2, sections 5.4/5.5).
// Framework-FREE: stdlib + atlas headers only.
//
// WHAT THIS PINS, AND WHY EACH ONE IS A DEFECT SOMEBODY ELSE ALREADY SHIPPED.
//
//  1. A ROTATION IS NOT A MOVE. Atlas PIBT derives the ACTION from the CLAIMED CELL, so a
//     robot that turns toward a neighbour has CLAIMED that neighbour without entering it.
//     A reservation table that writes the claim into the occupancy grid makes the robot
//     appear to be in TWO cells, and the edge test then reports a phantom head-on swap
//     against anybody leaving the cell it is still standing in. So the claim is a separate
//     ledger: it blocks others from ENTERING the cell, and it never fabricates a traversal.
//
//  2. EXCLUDING A ROBOT MUST REMOVE EXACTLY ITS OWN RESERVATIONS. Refinement replans robot
//     i against everybody else's guidance. If the exclusion is off by one path -- or leaves
//     the OLD path of i behind -- then i is planning around a GHOST of itself, and it will
//     detour around a route it is in the middle of abandoning. This is why the table is a
//     VALUE rebuilt from the bank rather than a mutable structure that is cleared and
//     re-enrolled: there is no state to get out of sync.
//
//  3. A CUT RETURNS A WHOLE PATH OR THE PRIOR ONE -- NEVER PARTIAL DATA. A half-built
//     A* answer is indistinguishable from a real one at the call site, and this repo has
//     already paid for exactly that (a goal field that returned a tentative bound as if it
//     were settled). So an expired deadline returns the seed it was handed, or a terminal
//     hold, and nothing else.
//
//  4. THE COST KEY IS INTEGRAL. No float, no epsilon, no rand, no address. The reference
//     breaks its collision ties with a 1e-7 float and shuffles its successors with a
//     mt19937; neither can enter Atlas. Ten identical calls must return the identical path.
#include <cstdio>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "geom/box_motion.h"
#include "joint/goal_distance.h"
#include "joint/lllg/guidance_search.h"
#include "joint/lllg/local_guidance.h"
#include "joint/lllg/soft_reservations.h"
#include "joint/lllg/types.h"
#include "runtime/deadline.h"

namespace {

using atlas::Act;
using atlas::BoundaryState;
using atlas::ClockFn;
using atlas::Deadline;
using atlas::GoalDistance;
using atlas::GridView;
using atlas::GuidancePath;
using atlas::GuidanceSeed;
using atlas::GuidanceStep;
using atlas::LocalGuidanceBank;
using atlas::LocalGuidanceInput;
using atlas::LocalGuidanceResult;
using atlas::RobotState;
using atlas::SmallLllgProfile;
using atlas::SoftReservationTable;
using atlas::WarmStartCause;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_guidance: FAIL: %s\n", what);
    }
}

// ------------------------------------------------------------------ fixtures ----

// A straight 8-cell corridor: row 1 of a 3x8 grid. The ONLY route from 8 to 12 is four
// forward moves, so "the exact shortest oriented guidance path" has exactly one answer and
// the test cannot be passed by a lucky tie-break.
struct Corridor {
    std::vector<int> walls;
    GridView grid;
    Corridor() : walls(3 * 8, 1) {
        for (int c = 0; c < 8; ++c) walls[static_cast<std::size_t>(8 + c)] = 0;
        grid.rows = 3;
        grid.cols = 8;
        grid.map = &walls;
    }
};

// A 5x5 RING with a wall in the middle. From cell 11 facing EAST the cell ahead (12) is
// that wall, so the robot must go round -- and the two ways round are EXACTLY symmetric:
// seven action slots each, three rotations each. That symmetry is the point: the only
// thing that can separate them is the collision term, so a fixture that picks the free
// detour is measuring the cost key and nothing else.
//
//   row0  # # # # #
//   row1  # 6 7 8 #
//   row2  # 11 [] 13 #      11 = start, 13 = goal, 12 = wall
//   row3  # 16 17 18 #
//   row4  # # # # #
struct Ring {
    std::vector<int> walls;
    GridView grid;
    Ring() : walls(5 * 5, 1) {
        for (const int c : {6, 7, 8, 11, 13, 16, 17, 18}) {
            walls[static_cast<std::size_t>(c)] = 0;
        }
        grid.rows = 5;
        grid.cols = 5;
        grid.map = &walls;
    }
};

// A SHORT blocked corridor beside a LONG clear one. This fixture exists because the ring
// above cannot see the collision penalty at all: there the two routes are the same length,
// so the multiplicity tie-break alone picks the free one and `collision_penalty` could be
// zero -- dead -- without a single assertion moving. Here the blocked route is SHORTER, so
// only key 1 (elapsed + penalty * colliding_slots) can reject it, and the registered value
// 2 is the difference between rejecting it and taking it. A knob nobody can measure is a
// knob this planner has already shipped.
//
//   row0  #########
//   row1  #.......#      10 11 12 13 14 15 16   the long way round
//   row2  #.#####.#      19 . . . . . 25
//   row3  #.......#      28 29 30 31 32 33 34   the short way: 28 -> 34, six forward moves
//   row4  #########                             with robots parked on 30 31 32 33
struct Bypass {
    std::vector<int> walls;
    GridView grid;
    Bypass() : walls(5 * 9, 1) {
        for (int c = 1; c <= 7; ++c) {
            walls[static_cast<std::size_t>(9 + c)] = 0;   // row1: 10..16
            walls[static_cast<std::size_t>(27 + c)] = 0;  // row3: 28..34
        }
        walls[19] = 0;
        walls[25] = 0;
        grid.rows = 5;
        grid.cols = 9;
        grid.map = &walls;
    }
};

GuidancePath hold_path(int robot, int cell, int ori, int slots) {
    GuidancePath p;
    p.robot = robot;
    p.root = BoundaryState(cell, ori);
    for (int t = 0; t < slots; ++t) {
        p.steps.push_back(GuidanceStep{t, Act::W, cell, cell, ori});
    }
    return p;
}

// One FORWARD step, spelled out by hand so the table tests do not depend on the search.
GuidancePath fw_path(int robot, int from, int to, int ori) {
    GuidancePath p;
    p.robot = robot;
    p.root = BoundaryState(from, ori);
    p.steps.push_back(GuidanceStep{0, Act::FW, to, to, ori});
    return p;
}

Deadline expired_deadline() {
    // safe deadline = 0 + 100 - 10 = 90; the clock is already past it.
    return Deadline::create(0, 100, 10, ClockFn([] { return 1000LL; }));
}

// --------------------------------------------------------- soft reservations ----

void vertex_edge_and_terminal_are_each_counted() {
    // r0: 10 -> 11 (east).  r1: 11 -> 10 (west).  A head-on swap across the 10-11 edge.
    // r2: an EMPTY path parked on 20 -- it never moves again, so it occupies 20 for every
    // slot AFTER its path ends, which is exactly what the terminal ledger is for.
    std::vector<GuidancePath> bank = {
        fw_path(0, 10, 11, atlas::kEast),
        fw_path(1, 11, 10, atlas::kWest),
        hold_path(2, 20, atlas::kEast, 0),
    };
    const SoftReservationTable t = SoftReservationTable::build(bank, 8, 25, -1);

    // VERTEX: a third robot entering 11 at slot 0 meets r0 there.
    // EDGE: it also crosses r1, who is going the other way down the same edge.
    check(t.collisions(0, 10, 11) == 2, "vertex + opposite edge are both counted");

    // Drop r1 and the EDGE term must vanish while the VERTEX term survives.
    check(t.collisions(0, 10, 11) - 1 ==
              SoftReservationTable::build(bank, 8, 25, 1).collisions(0, 10, 11),
          "excluding the swapping robot removes exactly the edge it contributed");

    // TERMINAL: r2's path ENDED at slot 0, so 20 is occupied from slot 1 onward. The
    // vertex ledger cannot see it -- there is no step that puts r2 there -- and a table
    // that only had a vertex ledger would route a robot straight through a parked one.
    check(t.collisions(0, 19, 20) == 0, "a parked robot is not in the vertex ledger");
    check(t.terminal_collisions(0, 20) == 1, "terminal occupation is counted");
    check(t.terminal_collisions(7, 20) == 1, "terminal occupation does not expire");
    check(t.terminal_collisions(0, 21) == 0, "terminal occupation is per cell");

    // THE DOUBLE-COUNT BOUNDARY. r0's path ENDS on cell 11 at slot 1, so slot 1 is where the
    // occupancy ledger already has it. It becomes a TERMINAL occupant strictly afterwards. An
    // inclusive bound here would price every arrived robot's cell twice -- once as a body and
    // once as a ghost -- and multiplicity is the secondary key of the whole cost function, so
    // the fleet would detour around arrived robots twice as hard as around moving ones.
    check(t.collisions(0, 10, 11) - t.collisions(0, 12, 11) == 1,
          "r0 is in the occupancy ledger on the slot its path ends");
    check(t.terminal_collisions(0, 11) == 0,
          "a robot's last occupied slot is NOT also its first terminal slot");
    check(t.terminal_collisions(1, 11) == 1, "it is terminal strictly after its path ends");
}

void excluding_a_robot_removes_only_its_own_reservations() {
    std::vector<GuidancePath> bank = {
        fw_path(0, 10, 11, atlas::kEast),
        fw_path(1, 11, 10, atlas::kWest),
        hold_path(2, 20, atlas::kEast, 4),
        hold_path(3, 7, atlas::kEast, 4),
    };
    std::vector<GuidancePath> without_3(bank.begin(), bank.begin() + 3);

    const SoftReservationTable excluded = SoftReservationTable::build(bank, 8, 25, 3);
    const SoftReservationTable absent = SoftReservationTable::build(without_3, 8, 25, -1);

    bool same = true;
    for (int slot = 0; slot < 8; ++slot) {
        for (int from = 0; from < 25; ++from) {
            for (int to = 0; to < 25; ++to) {
                if (excluded.collisions(slot, from, to) != absent.collisions(slot, from, to)) {
                    same = false;
                }
            }
            if (excluded.terminal_collisions(slot, from) !=
                absent.terminal_collisions(slot, from)) {
                same = false;
            }
        }
    }
    check(same, "excluding robot i == building the bank without robot i");
}

void a_turn_reserves_the_claimed_cell_without_executing_the_transition() {
    // r3 stands on 6 facing EAST and turns CLOCKWISE toward SOUTH. Atlas PIBT expresses
    // that turn as a CLAIM on cell 11 (the cell it is turning toward); the robot itself
    // does not leave cell 6.
    GuidancePath p;
    p.robot = 3;
    p.root = BoundaryState(6, atlas::kEast);
    p.steps.push_back(GuidanceStep{0, Act::CR, /*claimed=*/11, /*resulting=*/6, atlas::kSouth});
    const SoftReservationTable t = SoftReservationTable::build({p}, 8, 25, -1);

    check(t.collisions(0, 7, 11) == 1, "a turn RESERVES the cell it claims");
    check(t.collisions(0, 7, 6) == 1, "the turning robot is still standing in its own cell");
    // THE PHANTOM SWAP. If the claim were written into the occupancy ledger, r3 would look
    // like it had moved 6 -> 11, and a robot coming the other way (11 -> 6) would see an
    // opposite-edge collision that never happens. Vertex only: exactly 1, never 2.
    check(t.collisions(0, 11, 6) == 1, "a turn does not fabricate a 6->11 traversal");
}

// -------------------------------------------------------------- guidance A* ----

void no_collision_fixture_returns_the_exact_shortest_oriented_path() {
    const Corridor fx;
    GoalDistance dist(fx.grid);
    dist.begin_window(1 << 20);

    LocalGuidanceBank bank(fx.grid, SmallLllgProfile{});
    LocalGuidanceInput in;
    in.roots = {BoundaryState(8, atlas::kEast)};
    in.goal_cell = {12};
    in.order = {0};
    in.task_generation = 7;

    const LocalGuidanceResult r = bank.build(in, dist, Deadline::unlimited());
    check(r.paths.size() == 1, "one path per robot");
    const GuidancePath& p = r.paths[0];
    check(static_cast<int>(p.steps.size()) == 8, "the path fills the guidance horizon");

    bool exact = true;
    for (int t = 0; t < 4; ++t) {
        const GuidanceStep& s = p.steps[static_cast<std::size_t>(t)];
        if (s.requested_action != Act::FW) exact = false;
        if (s.resulting_cell != 9 + t) exact = false;
        if (s.claimed_cell != 9 + t) exact = false;
        if (s.resulting_orientation != atlas::kEast) exact = false;
        if (s.action_slot != t) exact = false;
    }
    check(exact, "four forward moves down the corridor, oriented and slot-indexed");

    bool held = true;
    for (int t = 4; t < 8; ++t) {
        const GuidanceStep& s = p.steps[static_cast<std::size_t>(t)];
        if (s.requested_action != Act::W || s.resulting_cell != 12) held = false;
    }
    check(held, "the arrived robot holds its errand for the rest of the horizon");
    check(p.first_claimed_cell() == 9, "first_claimed_cell is the first requested cell");
    check(r.stats.closes(), "the guidance ledger closes");
    check(r.stats.replanned_paths == 1, "the path was planned, not reused");
}

void two_route_fixture_takes_the_lower_conflict_detour() {
    const Ring fx;
    GoalDistance dist(fx.grid);
    dist.begin_window(1 << 20);

    // The two ways round cost SEVEN slots each. Robot 1 is parked in the north corridor,
    // so the north way costs one colliding slot on top -- and the collision penalty is 2.
    // 7 + 2 > 7: the detour is not a preference, it is arithmetic.
    LocalGuidanceBank bank(fx.grid, SmallLllgProfile{});
    LocalGuidanceInput in;
    in.roots = {BoundaryState(11, atlas::kEast), BoundaryState(7, atlas::kEast)};
    in.goal_cell = {13, 7};  // robot 1 is standing ON its errand: it holds
    in.order = {1, 0};       // the blocker is enrolled BEFORE the robot that must avoid it
    in.task_generation = 3;

    const LocalGuidanceResult r = bank.build(in, dist, Deadline::unlimited());
    const GuidancePath& p = r.paths[0];

    check(p.steps.size() == 8, "the detour fills the guidance horizon");
    check(p.steps[0].requested_action == Act::CR, "it turns SOUTH, away from the blocker");
    check(p.steps[0].claimed_cell == 16, "the turn claims the cell it turns toward");
    check(p.steps[0].resulting_cell == 11, "the turn does not move the robot");
    check(p.steps[0].resulting_orientation == atlas::kSouth, "the turn changes the facing");

    bool north_free = true;
    for (const GuidanceStep& s : p.steps) {
        if (s.resulting_cell == 6 || s.resulting_cell == 7 || s.resulting_cell == 8) {
            north_free = false;
        }
    }
    check(north_free, "the chosen route never enters the blocked corridor");

    bool arrives = false;
    for (const GuidanceStep& s : p.steps) {
        if (s.resulting_cell == 13) arrives = true;
    }
    check(arrives, "the detour still reaches the errand inside the horizon");
    check(r.paths[1].steps.size() == 8, "the arrived blocker holds for the whole horizon");
}

void the_collision_penalty_moves_a_decision_length_alone_would_not() {
    const Bypass fx;
    GoalDistance dist(fx.grid);
    dist.begin_window(1 << 20);

    check(dist.distance(34, 28) == 6, "the blocked route is SIX cells; the clear one is far longer");

    LocalGuidanceBank bank(fx.grid, SmallLllgProfile{});
    LocalGuidanceInput in;
    in.roots = {BoundaryState(28, atlas::kEast), BoundaryState(30, atlas::kEast),
                BoundaryState(31, atlas::kEast), BoundaryState(32, atlas::kEast),
                BoundaryState(33, atlas::kEast)};
    in.goal_cell = {34, 30, 31, 32, 33};  // robots 1..4 are parked ON their errands
    in.order = {1, 2, 3, 4, 0};
    in.task_generation = 11;

    const LocalGuidanceResult r = bank.build(in, dist, Deadline::unlimited());
    const GuidancePath& p = r.paths[0];

    // THE ARITHMETIC THIS PINS. The short route reaches the errand in 6 slots but crosses
    // four parked robots, so key 1 prices it 6 + 2*4 = 14. The long way round is still 4
    // cells from the errand when the 8-slot horizon runs out, and key 1 prices that frontier
    // 8 + 4 + 0 = 12. Twelve beats fourteen -- but ONLY at penalty 2. At penalty 1 the short
    // route prices 10 and wins; at penalty 0 it prices 6 and wins outright. The registered
    // value is load-bearing, and this is the assertion that says so.
    check(p.steps[0].requested_action == Act::CCR, "it turns NORTH, out of the blocked aisle");
    check(p.steps[1].requested_action == Act::FW && p.steps[1].resulting_cell == 19,
          "it commits to the long way round");

    bool crossed_a_parked_robot = false;
    for (const GuidanceStep& s : p.steps) {
        if (s.resulting_cell >= 30 && s.resulting_cell <= 33) crossed_a_parked_robot = true;
    }
    check(!crossed_a_parked_robot, "the priced route never crosses a parked robot");
    check(r.stats.replanned_paths == 1, "only the moving robot is replanned");
    check(r.stats.terminal_hold_paths == 4, "the four arrived robots hold");
    check(r.stats.closes(), "the guidance ledger closes");
}

// The bank pads every path it produces to the full horizon, so inside the bank a robot's
// position is known at every slot from the occupancy ledger and the TERMINAL ledger never
// fires. It is not decoration: the table and the search are public values that the LaCAM
// high-level search drives directly, seeding a successor node's guidance from its parent's
// -- and THAT snapshot is short. So the terminal branch is pinned where it is actually
// reachable, against a bank of zero-step paths, rather than left as an unexercised claim.
void terminal_occupancy_diverts_a_route_when_the_blocker_path_is_short() {
    const Bypass fx;
    GoalDistance dist(fx.grid);
    dist.begin_window(1 << 20);

    // Four parked robots with NO steps at all. Their cells appear in the occupancy ledger
    // only at slot 0; every later slot is the terminal ledger's word alone.
    std::vector<GuidancePath> parked;
    for (int k = 0; k < 4; ++k) {
        parked.push_back(hold_path(1 + k, 30 + k, atlas::kEast, /*slots=*/0));
    }
    const SoftReservationTable table = SoftReservationTable::build(parked, 8, 45, /*exclude=*/0);
    check(table.collisions(1, 29, 30) == 0, "a zero-step path leaves no occupancy after slot 0");
    check(table.terminal_collisions(1, 30) == 1, "the terminal ledger is the only witness");

    atlas::GuidanceSearch search(fx.grid, SmallLllgProfile{});
    atlas::GuidanceRequest req;
    req.robot = 0;
    req.root = BoundaryState(28, atlas::kEast);
    req.goal_cell = 34;
    req.task_generation = 13;

    atlas::GuidanceSearchStats st;
    const GuidancePath p =
        search.plan(req, dist, table, Deadline::unlimited(), /*prior=*/nullptr, st);

    check(st.outcome == atlas::GuidanceOutcome::kPlanned, "the search planned a path");
    check(p.steps[0].requested_action == Act::CCR, "terminal occupancy alone diverts the route");
    bool crossed = false;
    for (const GuidanceStep& s : p.steps) {
        if (s.resulting_cell >= 30 && s.resulting_cell <= 33) crossed = true;
    }
    check(!crossed, "the route priced the parked robots it can only see terminally");
    check(st.expansions > 0, "the search actually expanded nodes");
}

void ten_identical_calls_return_the_identical_path() {
    const Ring fx;
    std::vector<GuidanceStep> first;
    bool identical = true;

    for (int trial = 0; trial < 10; ++trial) {
        GoalDistance dist(fx.grid);
        dist.begin_window(1 << 20);
        LocalGuidanceBank bank(fx.grid, SmallLllgProfile{});
        LocalGuidanceInput in;
        in.roots = {BoundaryState(11, atlas::kEast), BoundaryState(7, atlas::kEast)};
        in.goal_cell = {13, 7};
        in.order = {1, 0};
        in.task_generation = 3;

        const LocalGuidanceResult r = bank.build(in, dist, Deadline::unlimited());
        if (trial == 0) {
            first = r.paths[0].steps;
            continue;
        }
        if (r.paths[0].steps.size() != first.size()) {
            identical = false;
            continue;
        }
        for (std::size_t k = 0; k < first.size(); ++k) {
            const GuidanceStep& a = first[k];
            const GuidanceStep& b = r.paths[0].steps[k];
            if (a.requested_action != b.requested_action || a.claimed_cell != b.claimed_cell ||
                a.resulting_cell != b.resulting_cell ||
                a.resulting_orientation != b.resulting_orientation) {
                identical = false;
            }
        }
    }
    check(identical, "ten identical calls return the identical path");
}

// ------------------------------------------------------------ deadline / seeds ----

void an_expired_deadline_returns_the_seed_or_a_hold_never_partial_data() {
    const Corridor fx;
    GoalDistance dist(fx.grid);
    dist.begin_window(1 << 20);

    GuidanceSeed seed;
    seed.robot = 0;
    seed.goal_cell = 12;
    seed.root = BoundaryState(8, atlas::kEast);
    seed.actions = {Act::FW, Act::FW};

    LocalGuidanceBank bank(fx.grid, SmallLllgProfile{});
    LocalGuidanceInput in;
    in.roots = {BoundaryState(8, atlas::kEast), BoundaryState(14, atlas::kWest)};
    in.goal_cell = {12, 9};
    in.order = {0, 1};
    in.seeds = {seed};  // robot 1 has NO seed
    in.task_generation = 1;

    const LocalGuidanceResult r = bank.build(in, dist, expired_deadline());

    // The seeded robot gets its SEED back -- terminal-padded, never truncated.
    const GuidancePath& p0 = r.paths[0];
    check(p0.steps.size() == 8, "a cut seed is padded to the horizon, not returned short");
    check(p0.steps[0].requested_action == Act::FW && p0.steps[0].resulting_cell == 9,
          "the cut returns the PRIOR seed, unchanged");
    check(p0.steps[1].resulting_cell == 10, "the whole seed suffix survives the cut");
    check(p0.steps[2].requested_action == Act::W && p0.steps[2].resulting_cell == 10,
          "the seed's tail is a terminal hold, not a fabricated move");

    // The unseeded robot gets a TERMINAL HOLD. Never a partial path, never an empty one.
    const GuidancePath& p1 = r.paths[1];
    check(p1.steps.size() == 8, "an unseeded robot cut at the deadline holds for the horizon");
    bool all_wait = true;
    for (const GuidanceStep& s : p1.steps) {
        if (s.requested_action != Act::W || s.resulting_cell != 14) all_wait = false;
    }
    check(all_wait, "the terminal hold holds the ROOT cell");

    check(r.stats.reused_paths == 1, "the seeded robot's path was reused");
    check(r.stats.terminal_hold_paths == 1, "the unseeded robot's path is a terminal hold");
    check(r.stats.replanned_paths == 0, "an expired deadline plans nothing");
    check(r.stats.closes(), "the guidance ledger closes under a cut");
}

void one_robot_goal_change_invalidates_only_that_robot_seed() {
    const Corridor fx;
    GoalDistance dist(fx.grid);
    dist.begin_window(1 << 20);

    GuidanceSeed stale;  // planned toward errand 15; the robot is now sent to 12
    stale.robot = 0;
    stale.goal_cell = 15;
    stale.root = BoundaryState(8, atlas::kEast);
    stale.actions = {Act::FW, Act::FW, Act::FW};

    GuidanceSeed live;
    live.robot = 1;
    live.goal_cell = 9;
    live.root = BoundaryState(14, atlas::kWest);
    live.actions = {Act::FW, Act::FW};

    LocalGuidanceBank bank(fx.grid, SmallLllgProfile{});
    LocalGuidanceInput in;
    in.roots = {BoundaryState(8, atlas::kEast), BoundaryState(14, atlas::kWest)};
    in.goal_cell = {12, 9};
    in.order = {0, 1};
    in.seeds = {stale, live};
    in.task_generation = 1;

    const LocalGuidanceResult r = bank.build(in, dist, Deadline::unlimited());
    const std::size_t new_task = static_cast<std::size_t>(WarmStartCause::kNewTask);
    const std::size_t reused = static_cast<std::size_t>(WarmStartCause::kReused);

    check(r.stats.warm_start_causes[new_task] == 1, "the stale seed is invalidated as kNewTask");
    check(r.stats.warm_start_causes[reused] == 1, "the live seed is still reused");
    check(r.stats.seed_slots_invalidated == 3, "exactly the stale robot's slots are dropped");
    check(r.stats.seed_slots_reused == 2, "exactly the live robot's slots are kept");
    check(r.stats.closes(), "every seed slot has exactly one fate");
}

// GEOMETRY ALONE IS THE MOST DANGEROUS SEED AVAILABLE. A suffix whose ROOT no longer matches
// the robot describes a robot that is somewhere else; a suffix whose actions no longer fit
// the map describes a world that is gone. Both look perfectly reusable from the outside, and
// both are refused WHOLE -- never truncated to the part that still happens to work, because
// a suffix that is half true is how a search learns a lie.
void a_seed_that_no_longer_fits_the_world_is_refused() {
    const Corridor fx;
    GoalDistance dist(fx.grid);
    dist.begin_window(1 << 20);

    GuidanceSeed displaced;  // rooted one cell east of where robot 0 actually stands
    displaced.robot = 0;
    displaced.goal_cell = 12;
    displaced.root = BoundaryState(9, atlas::kEast);
    displaced.actions = {Act::FW, Act::FW};

    GuidanceSeed impossible;  // robot 1 is at the east END of the corridor: FW leaves the map
    impossible.robot = 1;
    impossible.goal_cell = 8;
    impossible.root = BoundaryState(15, atlas::kEast);
    impossible.actions = {Act::FW};

    LocalGuidanceBank bank(fx.grid, SmallLllgProfile{});
    LocalGuidanceInput in;
    in.roots = {BoundaryState(8, atlas::kEast), BoundaryState(15, atlas::kEast)};
    in.goal_cell = {12, 8};
    in.order = {0, 1};
    in.seeds = {displaced, impossible};
    in.task_generation = 2;

    const LocalGuidanceResult r = bank.build(in, dist, Deadline::unlimited());
    const std::size_t deviation = static_cast<std::size_t>(WarmStartCause::kStateDeviation);

    check(r.stats.warm_start_causes[deviation] == 2, "both seeds are refused as kStateDeviation");
    check(r.stats.seed_slots_invalidated == 3, "every slot of both seeds is invalidated");
    check(r.stats.seed_slots_reused == 0, "no slot of a refused seed is reused");
    check(r.paths[0].root.cell() == 8, "the replan roots where the robot ACTUALLY stands");
    check(r.paths[0].steps[0].resulting_cell == 9, "and it plans from there, not from the seed");
    check(r.stats.closes(), "every seed slot has exactly one fate");
}

// The bank pre-pads its own seeds, so a prior handed BACK by the bank is already whole. The
// LaCAM search does not: it seeds a successor node from its parent's guidance snapshot, which
// is one slot shorter every level down. A cut that returned that snapshot verbatim would hand
// the consumer a path that stops early -- indistinguishable, at the call site, from a robot
// that has arrived. So the cut pads, and this drives the search directly to prove it.
void a_cut_pads_a_short_prior_and_refuses_a_stale_one() {
    const Corridor fx;
    GoalDistance dist(fx.grid);
    dist.begin_window(1 << 20);

    GuidancePath prior;
    prior.robot = 0;
    prior.task_generation = 4;
    prior.root = BoundaryState(8, atlas::kEast);
    prior.steps.push_back(GuidanceStep{0, Act::FW, 9, 9, atlas::kEast});
    prior.steps.push_back(GuidanceStep{1, Act::FW, 10, 10, atlas::kEast});

    const SoftReservationTable empty = SoftReservationTable::build({}, 8, 24, -1);
    atlas::GuidanceSearch search(fx.grid, SmallLllgProfile{});

    atlas::GuidanceRequest req;
    req.robot = 0;
    req.root = BoundaryState(8, atlas::kEast);
    req.goal_cell = 12;
    req.task_generation = 4;

    atlas::GuidanceSearchStats st;
    const GuidancePath kept = search.plan(req, dist, empty, expired_deadline(), &prior, st);
    check(st.outcome == atlas::GuidanceOutcome::kSeedKept, "the cut kept the prior");
    check(st.deadline_cut, "and said so");
    check(kept.steps.size() == 8, "a SHORT prior is padded to the horizon by the cut itself");
    check(kept.steps[1].resulting_cell == 10, "the prior's own slots survive verbatim");
    check(kept.steps[7].requested_action == Act::W && kept.steps[7].resulting_cell == 10,
          "the pad is a terminal hold on the prior's last cell");

    // A prior from a DIFFERENT goal generation is not a prior. It is a robot being driven at
    // an errand that no longer exists, and it is refused however complete it looks.
    atlas::GuidanceRequest regen = req;
    regen.task_generation = 5;
    atlas::GuidanceSearchStats st2;
    const GuidancePath held = search.plan(regen, dist, empty, expired_deadline(), &prior, st2);
    check(st2.outcome == atlas::GuidanceOutcome::kTerminalHold,
          "a prior from another task generation is refused");
    check(held.steps.size() == 8 && held.steps[0].resulting_cell == 8,
          "and the robot holds where it stands instead");
}

void one_refinement_pass_leaves_no_ghost_reservation() {
    const Ring fx;
    GoalDistance dist(fx.grid);
    dist.begin_window(1 << 20);

    // Robot 0 is SEEDED with the north route -- straight through the parked robot 1. One
    // refinement pass must replan it south, and when it does, NOT ONE cell of the route it
    // abandoned may remain in the table. A ghost there would push the NEXT robot around a
    // corridor that nobody is using.
    GuidanceSeed north;
    north.robot = 0;
    north.goal_cell = 13;
    north.root = BoundaryState(11, atlas::kEast);
    north.actions = {Act::CCR, Act::FW, Act::CR, Act::FW, Act::FW, Act::CR, Act::FW};

    LocalGuidanceBank bank(fx.grid, SmallLllgProfile{});
    LocalGuidanceInput in;
    in.roots = {BoundaryState(11, atlas::kEast), BoundaryState(7, atlas::kEast)};
    in.goal_cell = {13, 7};
    in.order = {0, 1};
    in.seeds = {north};
    in.task_generation = 5;

    const LocalGuidanceResult r = bank.build(in, dist, Deadline::unlimited());

    // Build the table from the FINAL bank with robot 1 excluded: what is left is EXACTLY
    // robot 0's reservations. The north corridor must be empty in it.
    const SoftReservationTable only_zero = SoftReservationTable::build(r.paths, 8, 25, 1);
    bool ghost = false;
    for (int slot = 0; slot < 8; ++slot) {
        for (const int cell : {6, 7, 8}) {
            if (only_zero.collisions(slot, 11, cell) != 0) ghost = true;
            if (only_zero.terminal_collisions(slot, cell) != 0) ghost = true;
        }
    }
    check(!ghost, "the replaced seed leaves no reservation behind");
    check(r.stats.replanned_paths == 1, "the seeded robot was replanned, not merely reused");
    check(r.stats.closes(), "the guidance ledger closes after refinement");
}

void a_committed_robot_is_rooted_where_its_action_lands_it() {
    const Corridor fx;
    // Mid-FW: two ticks of five done, facing east from cell 8. The action WILL complete --
    // the executor cannot abandon it -- so guidance rooted at cell 8 would plan from a
    // state that will never exist again.
    const RobotState moving(0, 8, atlas::kEast, Act::FW, 2, 5, 1, 1, false, 0);
    const BoundaryState landed = atlas::guidance_root(moving, fx.grid.cols);
    check(landed.cell() == 9 && landed.orientation() == atlas::kEast,
          "a committed FW roots the guidance at the cell it lands in");

    const RobotState idle(1, 8, atlas::kEast, Act::NA, 0, 5, 1, 1, false, 0);
    const BoundaryState here = atlas::guidance_root(idle, fx.grid.cols);
    check(here.cell() == 8 && here.orientation() == atlas::kEast,
          "an uncommitted robot roots the guidance where it stands");
}

}  // namespace

int main() {
    vertex_edge_and_terminal_are_each_counted();
    excluding_a_robot_removes_only_its_own_reservations();
    a_turn_reserves_the_claimed_cell_without_executing_the_transition();
    no_collision_fixture_returns_the_exact_shortest_oriented_path();
    two_route_fixture_takes_the_lower_conflict_detour();
    the_collision_penalty_moves_a_decision_length_alone_would_not();
    terminal_occupancy_diverts_a_route_when_the_blocker_path_is_short();
    ten_identical_calls_return_the_identical_path();
    an_expired_deadline_returns_the_seed_or_a_hold_never_partial_data();
    one_robot_goal_change_invalidates_only_that_robot_seed();
    a_seed_that_no_longer_fits_the_world_is_refused();
    a_cut_pads_a_short_prior_and_refuses_a_stale_one();
    one_refinement_pass_leaves_no_ghost_reservation();
    a_committed_robot_is_rooted_where_its_action_lands_it();

    if (g_fail == 0) {
        std::fprintf(stderr, "lllg_guidance: OK (%d checks)\n", g_checks);
    } else {
        std::fprintf(stderr, "lllg_guidance: FAILED (%d of %d checks)\n", g_fail, g_checks);
    }
    return g_fail != 0;
}
