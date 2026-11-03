// P4/P5 RED -- THE SUCCESSOR GENERATOR + THE BOUNDED WINDOWED LaCAM SEARCH.
// Framework-FREE: stdlib + atlas headers only.
//
// WHAT THIS FILE HAS TO PROVE, AND WHY EACH ONE IS A DEFECT THIS PLANNER HAS ALREADY PAID FOR.
//
//  1. THE OUTER SEARCH MUST BE NECESSARY. The whole claim of this port is that a LaCAM
//     constraint tree finds joint successors that greedy causalPIBT cannot. A test suite in
//     which every fixture is solved by the FIRST (root-constraint) successor would be green
//     while measuring nothing -- exactly the `local_phi` shape the plan declares CLOSED. So
//     the flagship fixture DEADLOCKS causalPIBT: its greedy successor is the parent
//     configuration itself, forever, and the horizon is reachable ONLY through a non-root
//     low-level constraint. If that fixture ever starts passing without a branch, the
//     mechanism has quietly become a no-op and this test must say so.
//
//  2. A PARTIAL FLEET VECTOR IS NOT A SUCCESSOR. A deadline that cuts a PIBT step leaves
//     the robots it never reached standing still -- a complete-LOOKING vector that no search
//     ever chose. Publishing it would be publishing a plan nobody planned. So a cut step
//     produces NO successor at all, and the search returns the deepest COMPLETE prefix it
//     already certified.
//
//  3. EVERY EDGE CARRIES A CERTIFICATE RECEIPT. `certify` is the only safety authority in
//     Atlas. An edge stored without a receipt is an edge whose safety nobody can name later,
//     and "any candidate bypasses Atlas certification" is an IMMEDIATE STOP in the plan.
//
//  4. THE SEARCH MAY NOT INVENT A FUTURE TASK. A robot whose errand is unreachable must
//     stay un-arrived for the whole search. A search that quietly re-goaled it would report
//     arrivals the scheduler never granted.
//
//  5. TEN IDENTICAL CALLS, ONE ANSWER. No float, no rand, no address, no wall-clock in any
//     ordering key -- and the counters must match too, not just the path.
#include <cstdio>
#include <memory>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "geom/action_tube.h"
#include "geom/box_motion.h"
#include "joint/goal_distance.h"
#include "joint/lllg/config_key.h"
#include "joint/lllg/constraint_tree.h"
#include "joint/lllg/guidance_search.h"
#include "joint/lllg/lacam_search.h"
#include "joint/lllg/successor_generator.h"
#include "joint/lllg/types.h"
#include "joint/pibt.h"
#include "runtime/deadline.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::BoundaryState;
using atlas::CertificateReceipt;
using atlas::ClockFn;
using atlas::Deadline;
using atlas::GoalDistance;
using atlas::GridView;
using atlas::GuidancePath;
using atlas::GuidanceSeed;
using atlas::GuidanceStep;
using atlas::HighLevelNodeId;
using atlas::LacamSearch;
using atlas::LllgOutcome;
using atlas::LllgSearchInput;
using atlas::LllgSearchResult;
using atlas::PibtCaps;
using atlas::RobotState;
using atlas::SmallLllgProfile;
using atlas::Successor;
using atlas::SuccessorGenerator;
using atlas::SuccessorRefusal;
using atlas::SuccessorTelemetry;
using atlas::WarmStartCause;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_lacam_search: FAIL: %s\n", what);
    }
}

// ------------------------------------------------------------------ fixtures ----

// THE DEADLOCK POCKET. A 3-cell corridor with ONE alcove hanging off its middle.
//
//   row0  # # # # #
//   row1  # 6 7 8 #      the corridor
//   row2  # # 12  # #    the alcove, reachable only from 7
//   row3  # # # # #
//
// Two robots must SWAP: A starts on 7 facing EAST with errand 8; B sits on 8 facing WEST
// with errand 6. Neither can pass the other in a 1-wide corridor, and the alcove 12 is
// STRICTLY FARTHER from A's errand than standing still is -- so greedy causalPIBT will
// never rank it above a hold. Traced through joint/pibt.cpp by hand and confirmed by this
// suite: the root successor is A=W, B=W, i.e. the parent configuration, forever.
//
// The ONLY way out is a forced claim that puts A into the alcove: a low-level constraint the
// witness offers (12 IS among A's ranked candidates) and greedy ranking will never take. That
// is precisely the mechanism this port exists to add, so it is precisely what the flagship
// fixture must require.
struct Pocket {
    std::vector<int> walls;
    GridView grid;
    Pocket() : walls(4 * 5, 1) {
        for (const int c : {6, 7, 8, 12}) walls[static_cast<std::size_t>(c)] = 0;
        grid.rows = 4;
        grid.cols = 5;
        grid.map = &walls;
    }
};

// Two rooms with no door between them: 3x7, row1 free except cell 10.
//
//   row0  # # # # # # #
//   row1  # 8 9 [] 11 12 #     8,9 | 11,12   -- 10 is a WALL
//   row2  # # # # # # #
struct Split {
    std::vector<int> walls;
    GridView grid;
    Split() : walls(3 * 7, 1) {
        for (const int c : {8, 9, 11, 12}) walls[static_cast<std::size_t>(c)] = 0;
        grid.rows = 3;
        grid.cols = 7;
        grid.map = &walls;
    }
};

// A robot at an ACTION BOUNDARY: no committed action, counter at zero, an action costs `d`
// ticks. Everything the tube model needs and nothing it does not.
RobotState boundary(int id, int cell, int ori, int d = 3) {
    return RobotState(id, cell, ori, Act::NA, 0, d, 0, 0, false, 0);
}

Deadline unlimited() { return Deadline::unlimited(); }

Deadline expired() {
    // safe deadline = 0 + 100 - 10 = 90 ms; the clock is already an order of magnitude past it.
    return Deadline::create(0, 100, 10, ClockFn([] { return 1000LL; }));
}

// A clock that advances one millisecond per READ. It cuts the search at a point nobody chose
// in advance -- which is the whole point: the invariant under test is that WHEREVER it cuts,
// the returned prefix is complete for every robot.
Deadline ticking(long long budget_ms) {
    auto now = std::make_shared<long long>(0);
    return Deadline::create(0, budget_ms, 0, ClockFn([now] { return (*now)++; }));
}

SmallLllgProfile small_profile(int horizon) {
    SmallLllgProfile p;
    p.search_horizon = horizon;
    p.guidance_horizon = horizon + 3;
    return p;
}

LllgSearchInput pocket_input() {
    LllgSearchInput in;
    in.states = {boundary(0, 7, atlas::kEast), boundary(1, 8, atlas::kWest)};
    in.goal_cell = {8, 6};
    in.priority_order = {0, 1};
    return in;
}

int motions_in(const std::vector<Act>& v) {
    int m = 0;
    for (const Act a : v) {
        if (atlas::is_motion(a)) ++m;
    }
    return m;
}

// ---------------------------------------------------------- successor generator ----

void the_greedy_successor_of_the_pocket_is_a_deadlock() {
    // The premise of every LaCAM assertion below. If this ever fails, the fixture has stopped
    // being a fixture and the flagship test is measuring a search that was never needed.
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;

    const std::vector<RobotState> states = {boundary(0, 7, atlas::kEast),
                                            boundary(1, 8, atlas::kWest)};
    const Successor s = gen.generate(states, {0, 0}, {8, 6}, {0, 1}, {}, {}, dist, unlimited(),
                                     /*step_id=*/0, tel);

    check(s.produced, "the greedy step still produces a certified successor");
    check(s.actions.size() == 2, "the fleet vector is complete");
    check(s.actions[0] == Act::W && s.actions[1] == Act::W,
          "PREMISE: greedy causalPIBT deadlocks in the pocket -- both robots hold");
    check(s.child[0].cell() == 7 && s.child[1].cell() == 8,
          "PREMISE: the greedy child configuration IS the parent");
    // 12 is ranked -- it is simply ranked LAST. A constraint tree can therefore reach it and
    // a greedy ranking never will. That gap is the mechanism.
    bool alcove_ranked = false;
    for (const int c : s.witness.candidates[0]) {
        if (c == 12) alcove_ranked = true;
    }
    check(alcove_ranked, "PREMISE: the alcove is among A's ranked candidates");
    check(s.witness.candidates[0][0] == 8, "PREMISE: greedy ranks the errand cell first");
}

void a_full_action_slot_is_advanced_not_one_tick() {
    // The child configuration is the state a COMPLETE action lands the robot in. Advancing one
    // TICK would put the search in a state the executor never publishes from, and every
    // certificate below it would be about a fleet that does not exist.
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;

    const std::vector<RobotState> states = {boundary(0, 6, atlas::kEast, /*d=*/3)};
    const Successor s =
        gen.generate(states, {0}, {8}, {0}, {}, {}, dist, unlimited(), 0, tel);

    check(s.produced && s.actions[0] == Act::FW, "the lone robot goes forward");
    check(s.child[0].cell() == 7, "one FULL action slot moved it exactly one cell");
    check(s.child[0].counter_count() == 0 && s.child[0].current_action() == Act::NA,
          "the child configuration sits at an action boundary, not mid-action");
    check(s.child[0].robot_id() == 0, "identity survives the tube round trip");
}

void an_invalid_constraint_is_refused_and_counted_never_relaxed_to_a_wait() {
    // A W the search believes was a forced move is a lie it will build a whole subtree on and
    // prune forever. So an impossible node produces NO successor -- not a quiet hold.
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;

    const std::vector<RobotState> states = {boundary(0, 7, atlas::kEast)};
    // cell 2 is a WALL and is not even adjacent to 7.
    const Successor s =
        gen.generate(states, {0}, {8}, {0}, {}, /*forced=*/{2}, dist, unlimited(), 0, tel);

    check(!s.produced, "an invalid constraint node produces NO successor");
    check(s.refusal == SuccessorRefusal::kInvalidConstraint, "and it is TYPED");
    check(s.actions.empty(), "no fleet vector is fabricated");
    check(tel.refused_invalid_constraint == 1, "the refusal is counted");
    check(tel.requested == 1 && tel.certified == 0, "requested >= certified holds");
    check(tel.closes(), "the successor ledger closes");
}

void a_deadline_cut_step_is_not_a_successor() {
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;

    const std::vector<RobotState> states = {boundary(0, 7, atlas::kEast)};
    const Successor s = gen.generate(states, {0}, {8}, {0}, {}, {}, dist, expired(), 0, tel);

    check(!s.produced, "an expired deadline produces NO successor");
    check(s.refusal == SuccessorRefusal::kDeadline, "and it is TYPED as a deadline");
    check(s.actions.empty() && s.child.empty(), "never a half-filled configuration");
    check(tel.refused_deadline == 1 && tel.closes(), "the deadline refusal is counted");
}

void a_pibt_step_cut_MIDWAY_is_not_a_successor() {
    // THE REFUSAL THAT ACTUALLY MATTERS, AND THE ONE AN EXPIRED-CLOCK TEST CANNOT REACH. An
    // already-expired deadline is caught by the may_start() PRE-check, so it never exercises the
    // real defect: a deadline that fires INSIDE pibt_step's priority loop. pibt_step then stops
    // visiting robots and the ones it never reached hold -- and the vector it returns is
    // complete-LOOKING, fully certified, and NOBODY PLANNED IT. That vector is exactly what a
    // search must never branch on and a controller must never publish.
    //
    // pibt_step polls its clock every 64 robots, so reaching that branch needs a fleet larger
    // than 64 and a clock that is alive at entry and dead by the second poll. This fixture is
    // built to land precisely between those two reads.
    std::vector<int> walls(20 * 20, 0);
    GridView grid;
    grid.rows = 20;
    grid.cols = 20;
    grid.map = &walls;

    GoalDistance dist(grid);
    dist.begin_window(1 << 20);
    SuccessorGenerator gen(grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;

    std::vector<RobotState> states;
    std::vector<char> arrived;
    std::vector<int> goals;
    std::vector<int> order;
    for (int i = 0; i < 130; ++i) {
        states.push_back(boundary(i, i, atlas::kEast));
        arrived.push_back(0);
        goals.push_back(399 - i);
        order.push_back(i);
    }

    // safe deadline = 2 ms. The generator's own may_start() read sees 0 (alive). pibt_step's
    // first poll, at robot 64, sees 1 (alive). Its second, at robot 128, sees 2 -- DEAD, with two
    // robots left unvisited. That is a truncated joint decision, and it must not become a node.
    const Successor s = gen.generate(states, arrived, goals, order, {}, {}, dist, ticking(2),
                                     /*step_id=*/0, tel);

    check(!s.produced, "a step the clock cut MIDWAY is not a successor");
    check(s.refusal == SuccessorRefusal::kDeadline, "and it is TYPED as a deadline");
    check(s.actions.empty() && s.child.empty(),
          "the complete-LOOKING vector pibt_step returned is DISCARDED, not stored");
    check(tel.refused_deadline == 1 && tel.certified == 0 && tel.closes(),
          "the refusal is counted and the ledger closes");
}

void a_valid_forced_claim_drives_the_successor_and_certifies() {
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;

    const std::vector<RobotState> states = {boundary(0, 7, atlas::kEast)};
    // Force A into the alcove. From EAST that is a clockwise rotation, and Atlas derives the
    // ACTION from the CLAIMED CELL -- so the certified action must be CR and the robot must
    // still be standing on 7, now facing SOUTH.
    const Successor s =
        gen.generate(states, {0}, {8}, {0}, {}, /*forced=*/{12}, dist, unlimited(), 0, tel);

    check(s.produced && s.actions[0] == Act::CR, "the forced claim derives a rotation");
    check(s.child[0].cell() == 7 && s.child[0].orientation() == atlas::kSouth,
          "a rotation keeps the cell and changes the facing");
    check(s.witness.forced_honoured == 1, "the witness reports the honoured claim");
    check(s.receipt.verified, "the edge carries a verified certificate receipt");
    check(tel.certified == 1 && tel.closes(), "the ledger closes");
}

void guidance_moves_the_ranking_and_both_halves_are_counted() {
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;

    const std::vector<RobotState> states = {boundary(0, 7, atlas::kEast)};

    // Guidance asks for the alcove. Unguided, Atlas ranks the errand cell 8 first (proved
    // above), so this guidance genuinely CHANGES the order -- which is the counter the plan's
    // section 11.2 KILL bar reads ("guidance is built but does not change candidate order").
    GuidancePath g;
    g.robot = 0;
    g.root = BoundaryState(7, atlas::kEast);
    g.steps.push_back(GuidanceStep{0, Act::CR, /*claimed=*/12, /*resulting_cell=*/7,
                                   /*resulting_orientation=*/atlas::kSouth});

    const Successor s = gen.generate(states, {0}, {8}, {0}, {g}, {}, dist, unlimited(), 0, tel);

    check(s.produced && s.actions[0] == Act::CR, "the guided candidate is claimed and derived");
    check(tel.guided_first_choices_requested == 1, "the guided first choice is counted [requested]");
    check(tel.guided_first_choices_certified == 1, "and again when it survives [certified]");
    check(tel.rankings_changed_by_guidance == 1, "guidance moved the candidate order");
    check(tel.closes(), "the ledger closes");
}

void an_arrived_robot_stays_arrived_and_is_never_re_goaled() {
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;

    // A is standing ON its errand (7) with nothing else in the corridor.
    const std::vector<RobotState> states = {boundary(0, 7, atlas::kEast)};
    const Successor s = gen.generate(states, {0}, {7}, {0}, {}, {}, dist, unlimited(), 0, tel);
    check(s.produced && s.arrived[0] == 1, "standing on the errand sets arrived");
    check(s.arrived_count == 1, "and the count agrees");

    // Now PUSH it off the errand with a forced claim. Section 5.3: an arrived robot may be
    // pushed away, and its errand is NOT counted twice -- but it does not become UN-arrived,
    // and no new task appears from anywhere.
    SuccessorTelemetry tel2;
    const Successor s2 = gen.generate(s.child, s.arrived, {7}, {0}, {}, /*forced=*/{8}, dist,
                                      unlimited(), 1, tel2);
    check(s2.produced, "the arrived robot can still be moved");
    check(s2.arrived[0] == 1, "arrival is MONOTONE: being pushed away does not un-arrive it");
}

// ------------------------------------------------------------------ the search ----

void the_first_successor_deadlocks_and_a_low_level_branch_reaches_the_horizon() {
    // THE FLAGSHIP. Greedy causalPIBT cannot solve the pocket at ANY depth (proved above: its
    // successor is the parent). Only a forced claim into the alcove makes progress, and the
    // search has to find it by popping a NON-ROOT low-level constraint.
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(4), PibtCaps{});

    const LllgSearchResult r = search.run(pocket_input(), dist, unlimited());

    check(r.horizon_reached, "the search reaches the horizon");
    check(r.outcome == LllgOutcome::kSelected, "and reports a SELECTED plan");
    check(r.depth == 4, "at exactly the profile's search horizon");
    check(r.actions.size() == 2, "the plan covers the whole fleet");
    check(r.actions[0].size() == 4 && r.actions[1].size() == 4,
          "every robot has an action for every slot -- never a partial fleet");

    // THE MECHANISM, ASSERTED AS A MECHANISM.
    //
    // What must NOT be asserted here is an OPTIMUM. This search is a bounded windowed
    // lookahead: it stops at the FIRST configuration to reach the horizon (plan 6.2 step 9), and
    // LaCAM*, LNS and Monte-Carlo trials are explicitly OUT OF SCOPE. A test demanding the
    // prettiest swap would be a test for an anytime optimizer nobody is allowed to build, and it
    // would go green only once somebody built one. Whether the plans this produces are BETTER is
    // a paired ABBA measurement on maze and room, not a unit test -- and this repo has an
    // expensive record of unit tests that asserted a score.
    //
    // What IS asserted is the thing the port exists for and the thing greedy causalPIBT provably
    // cannot do here: the fleet MOVES, and it moves because a NON-ROOT low-level constraint was
    // the thing that produced the first edge.
    check(r.telemetry.low_level_constraints_expanded >= 1, "a low-level constraint was expanded");
    check(r.telemetry.low_level_constraints_created > 1,
          "children beyond the shared root were created");
    check(r.telemetry.successors_requested > r.telemetry.successors_selected,
          "successors were tried and discarded before one was kept");
    check(r.telemetry.duplicate_configurations > 0,
          "the deadlocked successors reproduced their own parent and were discarded");
    check(motions_in(r.actions[0]) + motions_in(r.actions[1]) > 0,
          "the selected plan MOVES the fleet -- and the greedy successor never does, at any depth");
    check(r.predicted[0].cell() == 12,
          "A is in the alcove: the cell greedy ranks LAST and therefore never claims");

    // The sharpest form of the claim: FOLLOW the selected path back to its first edge and show
    // that the constraint that produced it is not the shared root. If this ever reads depth 0,
    // the outer search has become decoration and the whole port is the closed `local_phi` shape.
    if (r.depth < 1) {
        check(false, "there is no first edge to attribute -- the search produced no plan at all");
        return;
    }
    HighLevelNodeId cur = r.selected;
    while (search.high_level().get(cur).depth > 1) cur = search.high_level().get(cur).parent;
    const atlas::Transition& first =
        search.transitions().get(search.high_level().get(cur).incoming);
    check(search.constraints().get(first.constraint).depth >= 1,
          "the FIRST edge of the selected plan was forced by a NON-ROOT constraint");
    check(first.receipt.verified, "and that edge is certified");
}

void the_reconstructed_plan_replays_to_the_predicted_configuration() {
    // THE ORDER OF THE SLOTS IS THE PLAN. Reconstruction walks the parent chain BACKWARDS, so
    // the rows are filled back-to-front and then reversed -- and a reversal that is dropped, or
    // applied twice, produces a plan with exactly the right actions in exactly the wrong order.
    // Every counter still ties out, every receipt is still present, and the fleet drives into a
    // wall. So the invariant is not "the actions are all there": it is that REPLAYING them
    // through the same tube physics the executor runs lands the fleet on the configuration the
    // search says it predicted. Nothing but the true order satisfies that.
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(4), PibtCaps{});
    const LllgSearchInput in = pocket_input();
    const LllgSearchResult r = search.run(in, dist, unlimited());

    check(r.depth > 0, "there is a plan to replay");
    bool lands = true;
    for (std::size_t i = 0; i < in.states.size(); ++i) {
        atlas::TubeState t = in.states[i].to_tube_state();
        for (const Act a : r.actions[i]) {
            for (int tick = 0; tick < in.states[i].counter_max(); ++tick) {
                t = atlas::next_state(t, a, f.grid.cols);
            }
        }
        if (t.location != r.predicted[i].cell()) lands = false;
        if (t.orientation != r.predicted[i].orientation()) lands = false;
    }
    check(lands, "the published slots, replayed in order, land on the predicted configuration");
}

void every_reconstructed_edge_carries_a_certificate_receipt() {
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(4), PibtCaps{});
    const LllgSearchResult r = search.run(pocket_input(), dist, unlimited());

    check(static_cast<int>(r.receipts.size()) == r.depth,
          "one receipt per reconstructed EDGE, and no edge without one");
    bool all = !r.receipts.empty();
    for (const CertificateReceipt& c : r.receipts) {
        if (!c.verified) all = false;
    }
    check(all, "every edge's certificate is a VERIFIED resolver fixed point");
}

void explored_dedupes_equal_configurations_but_not_orientation_or_arrival() {
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(4), PibtCaps{});
    const LllgSearchResult r = search.run(pocket_input(), dist, unlimited());

    // The deadlocked successors reproduce their own parent, so the search MUST have discarded
    // them by key. A search that appended them would grow a node per pop forever.
    check(r.telemetry.duplicate_configurations > 0, "equal configurations are deduplicated");

    // ...and yet the search holds TWO nodes whose robots stand on the very same cells: the
    // root (A faces EAST on 7) and the node the alcove constraint produced (A faces SOUTH on
    // 7). A cell-only key would have collapsed them, and the alcove branch could never open.
    int same_cells_different_orientation = 0;
    const auto& hl = search.high_level();
    const auto& cfg = search.configurations();
    for (std::size_t a = 0; a < hl.size(); ++a) {
        for (std::size_t b = a + 1; b < hl.size(); ++b) {
            const auto& ca = cfg.get(hl.get(static_cast<int>(a)).config).states;
            const auto& cb = cfg.get(hl.get(static_cast<int>(b)).config).states;
            bool cells_equal = true;
            bool ori_equal = true;
            for (std::size_t i = 0; i < ca.size(); ++i) {
                if (ca[i].cell() != cb[i].cell()) cells_equal = false;
                if (ca[i].orientation() != cb[i].orientation()) ori_equal = false;
            }
            if (cells_equal && !ori_equal) ++same_cells_different_orientation;
        }
    }
    check(same_cells_different_orientation > 0,
          "two nodes share every cell and differ only in FACING -- and both survive");

    // And the arrival bits are in the key too: same fleet, same facings, one robot arrived.
    const std::vector<RobotState> st = {boundary(0, 7, atlas::kEast)};
    check(atlas::configuration_digest(st, {0}, 7) != atlas::configuration_digest(st, {1}, 7),
          "the arrival bits are part of the EXPLORED key");
}

void a_configuration_cycle_terminates_under_the_caps() {
    // The pocket contains a genuine cycle (rotate A clockwise four times and the configuration
    // returns). Under a node cap the search must STOP and still return a complete certified
    // prefix -- not spin, and not return half a fleet.
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    SmallLllgProfile p = small_profile(4);
    p.max_high_level_nodes = 2;  // the root plus exactly one successor
    LacamSearch search(f.grid, AgentSize{1.0f}, p, PibtCaps{});

    const LllgSearchResult r = search.run(pocket_input(), dist, unlimited());

    check(!r.horizon_reached, "the cap fired before the horizon");
    check(r.cuts.high_level_node_cap, "and it is TYPED as the node cap");
    check(r.depth == 1, "the deepest complete prefix under the cap is one action slot");
    check(r.actions.size() == 2 && r.actions[0].size() == 1 && r.actions[1].size() == 1,
          "the returned prefix is complete for EVERY robot");
    check(static_cast<int>(r.receipts.size()) == 1, "and the single edge is certified");
    check(static_cast<long long>(search.high_level().size()) <= p.max_high_level_nodes,
          "the arena never grew past the cap");
}

void a_deadline_cut_returns_the_deepest_complete_prefix_and_never_a_partial_fleet() {
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(4), PibtCaps{});

    // A clock that runs out mid-search. WHERE it cuts is not the assertion; that whatever it
    // returns is a complete fleet vector for every slot it claims to have, is.
    const LllgSearchResult r = search.run(pocket_input(), dist, ticking(6));

    check(r.cuts.deadline, "the cut is TYPED as a deadline");
    check(!r.horizon_reached, "and the horizon was not reached");
    check(r.predicted.size() == 2, "the returned configuration covers the whole fleet");
    bool complete = true;
    for (const std::vector<Act>& a : r.actions) {
        if (static_cast<int>(a.size()) != r.depth) complete = false;
    }
    check(complete, "EVERY robot has exactly `depth` actions -- never a partial fleet");
    check(static_cast<int>(r.receipts.size()) == r.depth, "and every edge is certified");
    check(r.depth == 0 ? r.outcome == LllgOutcome::kDeadline : r.outcome == LllgOutcome::kSelected,
          "a cut with nothing certified is a DEADLINE outcome, not a silent empty plan");
}

void an_immediately_expired_deadline_returns_no_plan_and_says_so() {
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(4), PibtCaps{});
    const LllgSearchResult r = search.run(pocket_input(), dist, expired());

    // `actions` has ONE ROW PER ROBOT and every row is EMPTY. It is not an empty vector: a
    // caller indexing by robot id must always find its row, and a depth-0 plan says "this robot
    // was given no action", never "this robot does not exist".
    check(r.depth == 0 && r.actions.size() == 2, "one row per robot, even with no plan");
    check(r.actions[0].empty() && r.actions[1].empty(), "and not one fabricated wait in them");
    check(r.receipts.empty(), "no edges, so no receipts");
    check(r.outcome == LllgOutcome::kDeadline, "the outcome names the deadline");
    check(r.cuts.deadline, "the cut is recorded");
    check(r.predicted.size() == 2, "the root configuration is still reported whole");
    check(r.telemetry.closes(), "the ledger closes even on the empty path");
}

void a_robot_with_no_path_to_its_goal_does_not_fabricate_a_future_task() {
    const Split f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(3), PibtCaps{});

    LllgSearchInput in;
    in.states = {boundary(0, 8, atlas::kEast), boundary(1, 11, atlas::kEast)};
    in.goal_cell = {12, 12};  // robot 0's errand is behind a wall it can never cross
    in.priority_order = {0, 1};

    const LllgSearchResult r = search.run(in, dist, unlimited());

    check(r.depth >= 1, "the reachable robot is still planned for");
    check(r.arrived[0] == 0, "the walled-off robot NEVER arrives");
    check(r.telemetry.closes(), "the ledger closes");

    // The errand vector the search reasoned about is the one it was handed, in every node.
    // There is no interface here through which a next task could appear, and this asserts the
    // consequence: nothing in the result claims robot 0 got anywhere.
    bool never_on_goal = true;
    for (std::size_t i = 0; i < search.configurations().size(); ++i) {
        const auto& c = search.configurations().get(static_cast<int>(i));
        if (c.arrived[0] != 0) never_on_goal = false;
        if (c.task_generation != search.configurations().get(0).task_generation) {
            never_on_goal = false;
        }
    }
    check(never_on_goal, "no node marks it arrived and no node changes the task generation");

    // THE ARRIVAL BITS ARE IN THE EXPLORED KEY, AND THIS IS THE FIXTURE THAT CAN SAY SO. In the
    // pocket nobody ever arrives, so a key that silently dropped the arrival bits would be
    // indistinguishable from a correct one there -- which is exactly how a mutant of this key
    // survived the first panel. Here robot 1 DOES reach its errand, so at least one node carries
    // a set bit, and the node's stored key can be recomputed against its configuration and must
    // agree. A key coarser than the physics discards configurations the search never visited.
    bool key_is_the_configuration = true;
    bool some_node_arrived = false;
    for (std::size_t i = 0; i < search.high_level().size(); ++i) {
        const atlas::HighLevelNode& nd = search.high_level().get(static_cast<int>(i));
        const atlas::LllgConfiguration& c = search.configurations().get(nd.config);
        for (const char bit : c.arrived) {
            if (bit != 0) some_node_arrived = true;
        }
        if (nd.digest != atlas::configuration_digest(c.states, c.arrived, c.task_generation)) {
            key_is_the_configuration = false;
        }
    }
    check(some_node_arrived, "PREMISE: some node really does carry an arrival bit");
    check(key_is_the_configuration,
          "every node's EXPLORED key is the digest of its configuration, arrival bits INCLUDED");
}

void only_the_root_seeds_from_the_previously_accepted_plan() {
    // Plan 6.2, step 5: the ROOT -- and ONLY the root -- seeds its guidance from the suffix of the
    // previously accepted plan; every other node inherits its parent's. That asymmetry is not
    // decoration, it is what makes this a LIFELONG planner rather than a cold one, and it needs a
    // counter that can only move if the accepted-plan path actually ran.
    //
    // kNewTask IS that counter. A parent-derived seed is built with the CURRENT errand by
    // construction, so it can never be invalidated as a new task. Only a seed handed in from
    // outside can carry a STALE errand -- and a stale errand is the single most dangerous warm
    // start there is, because a robot standing on the right cell for a goal that no longer exists
    // looks perfectly reusable and drives the fleet at nothing.
    const Pocket f;

    {   // A seed the fleet can still use: same errand, same root, and it replays through the map.
        GoalDistance dist(f.grid);
        dist.begin_window(1 << 20);
        LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(2), PibtCaps{});
        LllgSearchInput in = pocket_input();
        GuidanceSeed keep;
        keep.robot = 0;
        keep.goal_cell = 8;  // robot 0's CURRENT errand
        keep.root = BoundaryState(7, atlas::kEast);
        keep.actions = {Act::FW};
        in.root_seeds.push_back(keep);

        const LllgSearchResult r = search.run(in, dist, unlimited());
        check(r.telemetry.seed_slots_reused >= 1, "a live accepted-plan suffix is REUSED");
        check(r.telemetry.warm_start_causes[static_cast<std::size_t>(WarmStartCause::kReused)] >= 1,
              "and the cause names it");
        check(r.telemetry.closes(), "the ledger closes");
    }

    {   // The same seed, one errand out of date. It must be refused, by NAME.
        GoalDistance dist(f.grid);
        dist.begin_window(1 << 20);
        LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(2), PibtCaps{});
        LllgSearchInput in = pocket_input();
        GuidanceSeed stale;
        stale.robot = 0;
        stale.goal_cell = 6;  // the errand it was planned toward; the robot's errand is now 8
        stale.root = BoundaryState(7, atlas::kEast);
        stale.actions = {Act::FW};
        in.root_seeds.push_back(stale);

        const LllgSearchResult r = search.run(in, dist, unlimited());
        check(r.telemetry.warm_start_causes[static_cast<std::size_t>(WarmStartCause::kNewTask)] >= 1,
              "a seed whose errand is gone is refused as kNewTask -- and ONLY a root seed can be");
        check(r.telemetry.seed_slots_invalidated >= 1, "its slots are invalidated, not reused");
        check(r.telemetry.closes(), "the ledger still closes");
    }
}

void ten_identical_calls_return_identical_paths_and_identical_counters() {
    const Pocket f;
    LllgSearchResult first;
    for (int trial = 0; trial < 10; ++trial) {
        GoalDistance dist(f.grid);
        dist.begin_window(1 << 20);
        LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(4), PibtCaps{});
        const LllgSearchResult r = search.run(pocket_input(), dist, unlimited());
        if (trial == 0) {
            first = r;
            continue;
        }
        bool same = r.depth == first.depth && r.actions == first.actions &&
                    r.horizon_reached == first.horizon_reached;
        check(same, "ten identical calls return the identical path");
        const bool counters =
            r.telemetry.high_level_nodes_created == first.telemetry.high_level_nodes_created &&
            r.telemetry.high_level_nodes_expanded == first.telemetry.high_level_nodes_expanded &&
            r.telemetry.low_level_constraints_created ==
                first.telemetry.low_level_constraints_created &&
            r.telemetry.duplicate_configurations == first.telemetry.duplicate_configurations &&
            r.telemetry.successors_requested == first.telemetry.successors_requested &&
            r.telemetry.successors_certified == first.telemetry.successors_certified &&
            r.telemetry.pibt_nodes == first.telemetry.pibt_nodes;
        check(counters, "and the identical COUNTERS -- a path that matched by luck would not");
    }
}

void the_telemetry_ledger_closes_on_a_real_run() {
    const Pocket f;
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    LacamSearch search(f.grid, AgentSize{1.0f}, small_profile(4), PibtCaps{});
    const LllgSearchResult r = search.run(pocket_input(), dist, unlimited());

    check(r.telemetry.closes(), "the section 9 conservation laws hold");
    check(r.telemetry.successors_requested >= r.telemetry.successors_certified,
          "a candidate is not a certificate");
    check(r.telemetry.successors_certified >= r.telemetry.successors_selected,
          "a certificate is not a selection");
    check(r.telemetry.successors_selected == r.depth,
          "the selected successors are exactly the reconstructed edges");
    check(r.telemetry.guidance_paths ==
              r.telemetry.reused_paths + r.telemetry.replanned_paths +
                  r.telemetry.terminal_hold_paths,
          "every guidance path has exactly one provenance");
    check(r.telemetry.peak_arena_bytes > 0, "the arenas report their peak size");

    // A SUCCESSOR NODE'S GUIDANCE IS WARM-STARTED FROM ITS PARENT'S (plan 6.2, step 5). Only the
    // ROOT seeds from the previously accepted plan; every other node inherits. A search that
    // rebuilt each node's guidance from nothing would still be green on every other assertion in
    // this file -- and it would be running the paper's DEGRADED m=0 regime, which the plan
    // pre-registers as the first candidate explanation for a NULL. So the seeding has to be
    // visible in a counter, and this is the counter: with no root seeds supplied, EVERY seed slot
    // considered here came from a parent node.
    check(r.telemetry.seed_slots_considered > 0,
          "the successor nodes seeded their guidance from the PARENT node's guidance");
    check(r.telemetry.seed_slots_considered ==
              r.telemetry.seed_slots_reused + r.telemetry.seed_slots_invalidated,
          "and every one of those slots has exactly one fate");

    // AND THE INHERITANCE CHECK IS NOT VACUOUS -- WHICH IS A BOUND, NOT AN ANECDOTE.
    //
    // A parent's guidance is rooted where that guidance PREDICTED the robot would be after its
    // first slot, NOT where the robot actually ended up. Root it at the child's ACTUAL boundary
    // instead and the root check can never fail: the ledger then reports a healthy stream of
    // "reuse" while the mechanism replays stale suffixes from wherever the fleet happened to
    // drift. Merely asserting that SOME state deviation occurred does not catch that -- a replay
    // can still die on a wall -- so the assertion has to be the actual contract:
    //
    //   a seed is REUSED only for a robot that went where its parent's guidance said it would.
    //
    // The right-hand side is recomputed here from the ARENAS, independently of the code under
    // test, and it is an upper bound the implementation may not exceed.
    long long followed = 0;
    for (std::size_t i = 1; i < search.high_level().size(); ++i) {
        const atlas::HighLevelNode& node = search.high_level().get(static_cast<int>(i));
        const std::vector<GuidancePath>& pg =
            search.guidance().get(search.high_level().get(node.parent).guidance);
        const std::vector<RobotState>& cs = search.configurations().get(node.config).states;
        for (std::size_t rb = 0; rb < cs.size(); ++rb) {
            if (pg[rb].steps.size() < 2) continue;  // no suffix was on offer at all
            const BoundaryState actual = atlas::guidance_root(cs[rb], f.grid.cols);
            if (pg[rb].steps[0].resulting_cell == actual.cell() &&
                pg[rb].steps[0].resulting_orientation == actual.orientation()) {
                ++followed;
            }
        }
    }
    const long long reused =
        r.telemetry.warm_start_causes[static_cast<std::size_t>(WarmStartCause::kReused)];
    const long long deviated =
        r.telemetry.warm_start_causes[static_cast<std::size_t>(WarmStartCause::kStateDeviation)];
    check(reused <= followed,
          "a parent seed is REUSED only where the robot went where the guidance predicted");
    check(deviated > 0, "and a robot that went elsewhere is refused as a STATE DEVIATION");
    check(reused + deviated > 0, "PREMISE: parent seeds were actually offered and adjudicated");
}

}  // namespace

int main() {
    the_greedy_successor_of_the_pocket_is_a_deadlock();
    a_full_action_slot_is_advanced_not_one_tick();
    an_invalid_constraint_is_refused_and_counted_never_relaxed_to_a_wait();
    a_deadline_cut_step_is_not_a_successor();
    a_pibt_step_cut_MIDWAY_is_not_a_successor();
    a_valid_forced_claim_drives_the_successor_and_certifies();
    guidance_moves_the_ranking_and_both_halves_are_counted();
    an_arrived_robot_stays_arrived_and_is_never_re_goaled();

    the_first_successor_deadlocks_and_a_low_level_branch_reaches_the_horizon();
    every_reconstructed_edge_carries_a_certificate_receipt();
    the_reconstructed_plan_replays_to_the_predicted_configuration();
    explored_dedupes_equal_configurations_but_not_orientation_or_arrival();
    a_configuration_cycle_terminates_under_the_caps();
    a_deadline_cut_returns_the_deepest_complete_prefix_and_never_a_partial_fleet();
    an_immediately_expired_deadline_returns_no_plan_and_says_so();
    a_robot_with_no_path_to_its_goal_does_not_fabricate_a_future_task();
    only_the_root_seeds_from_the_previously_accepted_plan();
    ten_identical_calls_return_identical_paths_and_identical_counters();
    the_telemetry_ledger_closes_on_a_real_run();

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_lacam_search: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::fprintf(stderr, "lllg_lacam_search: OK (%d checks)\n", g_checks);
    return 0;
}
