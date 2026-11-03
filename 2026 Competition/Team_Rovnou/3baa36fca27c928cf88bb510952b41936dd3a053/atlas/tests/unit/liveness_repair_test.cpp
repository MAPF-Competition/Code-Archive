// Framework-free unit tests for the R5 JOINT LIVENESS REPAIR layer (recovery §4.8,
// defect D5, §7-R5; T4 deterministic liveness fixtures). Standard library + atlas headers
// only; linked against liveness_repair.cpp. RED-first, each fixture proving one mechanism:
//
//   * build_interaction_components: independent robots are singletons (step 1); conflicting
//     robots form one component (step 2);
//   * PRIORITY (not agent id) decides a contested cell -- the D5 fix (a doorway/bottleneck);
//   * PRIORITY INHERITANCE + EXACT REPAIR breaks a head-on-with-side-pocket deadlock the
//     greedy static order cannot, and the blocker inherits (moves to clear);
//   * BOUNDED BACKTRACKING / exact repair recovers a deadlock greedy alone cannot (disabling
//     exact leaves the top robot stuck; enabling it advances the robot);
//   * an OVER-BUDGET / pocketless deadlock is reported UNRESOLVED (never silent endless W),
//     and still emits safe certified W;
//   * FAIRNESS: a robot that keeps yielding accrues wait age (FairnessLedger) that raises
//     its priority until it wins -- no starvation over many cycles;
//   * a COMMITTED robot keeps its committed action through the repair;
//   * SAFETY: the repaired vector is always a resolver fixed point (certify(repaired) ==
//     repaired) -- the per-tick certificate is never weakened.
#include <cassert>
#include <cstdio>
#include <memory>
#include <optional>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "exec/certificate.h"
#include "exec/resolution_kernel.h"
#include "geom/action_tube.h"
#include "geom/box_motion.h"
#include "joint/fairness_ledger.h"
#include "joint/liveness_repair.h"
#include "joint/priority_seed.h"

using atlas::Act;
using atlas::AgentSize;
using atlas::ComponentGraph;
using atlas::GridView;
using atlas::RepairCaps;
using atlas::RepairResult;
using atlas::RobotState;

namespace {

std::vector<int> open_map(int rows, int cols) {
    return std::vector<int>(static_cast<std::size_t>(rows * cols), 0);
}
GridView view_of(int rows, int cols, const std::vector<int>& map) {
    return GridView{rows, cols, &map};
}
// A boundary robot with d=1 (instant one-tick actions), idle counter.
RobotState rb(int id, int cell, int ori, int tick = 0) {
    return RobotState(id, cell, ori, Act::NA, 0, 1, 0, 0, false, tick);
}
// A mid-action committed robot (counter started on `act`).
RobotState committed(int id, int cell, int ori, Act act, int count = 1, int d = 3) {
    return RobotState(id, cell, ori, act, count, d, 0, 0, false, 0);
}

// certify(repaired) must equal repaired: the repair only ever chooses a certified fixed
// point, so re-certifying it changes nothing (the safety authority is never weakened).
void assert_certified_fixed_point(const std::vector<RobotState>& states,
                                  const std::vector<Act>& acts, const GridView& grid) {
    std::vector<atlas::AgentState> prev;
    for (const RobotState& s : states) prev.push_back(s.to_tube_state());
    const atlas::KernelResult k = atlas::resolve(grid, prev, acts, AgentSize{1.0f});
    assert(k.decided == acts && "repaired vector must be a resolver fixed point");
}

// -----------------------------------------------------------------------------
// step 1/2: independent robots are singletons; conflicting robots form a component.
// -----------------------------------------------------------------------------
void components_split_independent_from_conflicted() {
    const int rows = 1, cols = 12;
    std::vector<int> map = open_map(rows, cols);
    GridView gv = view_of(rows, cols, map);
    // Robots 0,1 collide (0->1, 1->0 swap around cells 2,3); robot 2 far away is alone.
    std::vector<RobotState> states = {rb(0, 2, atlas::kEast), rb(1, 3, atlas::kWest),
                                      rb(2, 9, atlas::kEast)};
    std::vector<Act> proposed = {Act::FW, Act::FW, Act::FW};
    const ComponentGraph g =
        atlas::build_interaction_components(states, proposed, gv, AgentSize{1.0f});
    assert(g.component_of[0] == g.component_of[1] &&
           "head-on robots must share one component");
    assert(g.component_of[2] != g.component_of[0] &&
           "a far robot must be its own singleton component");
    assert(g.conflicted_count == 1 && "exactly one conflicted component");
    assert(g.singleton_count == 1 && "exactly one singleton (robot 2)");
    std::printf("[ok] components_split_independent_from_conflicted\n");
}

// -----------------------------------------------------------------------------
// D5 CORE: PRIORITY (not agent id) decides a contested cell (doorway/bottleneck).
// -----------------------------------------------------------------------------
void priority_not_id_wins_the_doorway() {
    const int rows = 3, cols = 3;
    std::vector<int> map = open_map(rows, cols);  // 3x3 open
    GridView gv = view_of(rows, cols, map);
    // Robot 0 at cell 3 (r1,c0) facing east -> cell 4 (centre).
    // Robot 1 at cell 1 (r0,c1) facing south -> cell 4 (centre). They contend for cell 4.
    std::vector<RobotState> states = {rb(0, 3, atlas::kEast), rb(1, 1, atlas::kSouth)};
    std::vector<Act> proposed = {Act::FW, Act::FW};
    std::vector<int> goals = {4, 4};

    // Priority order {1,0}: robot 1 is HIGHER priority though its id is LARGER. The frozen
    // id-order resolver would give cell 4 to robot 0; the repair must give it to robot 1.
    RepairResult hi1 = atlas::repair_seed(states, proposed, goals, /*order=*/{1, 0}, gv,
                                          AgentSize{1.0f});
    assert(hi1.proposed[1] == Act::FW && "higher-priority robot 1 must take the cell");
    assert(hi1.proposed[0] == Act::W && "lower-priority robot 0 must yield (not by id)");
    assert_certified_fixed_point(states, hi1.proposed, gv);

    // Flip the priority: now robot 0 wins. Proves the DECISION follows priority, not id.
    RepairResult hi0 = atlas::repair_seed(states, proposed, goals, /*order=*/{0, 1}, gv,
                                          AgentSize{1.0f});
    assert(hi0.proposed[0] == Act::FW && hi0.proposed[1] == Act::W &&
           "flipping priority flips the winner");
    std::printf("[ok] priority_not_id_wins_the_doorway\n");
}

// A one-cell-wide corridor in row 1 with a single side pocket (cell 2, north of cell 7).
//   row0: @ @ . @ @   (only the pocket, cell 2, is open)
//   row1: . . . . .   (the corridor: cells 5..9)
//   row2: @ @ @ @ @
static std::vector<int> pocket_corridor_map() {
    return std::vector<int>{1, 1, 0, 1, 1,
                            0, 0, 0, 0, 0,
                            1, 1, 1, 1, 1};
}

// Drive repair_seed as an execution loop: certify the repaired proposal, advance the fleet
// through the resolver mirror (next_state), and report how many ticks until `watch` robot
// reaches `goal_cell`. Records whether the exact repair fired / a blocker inherited.
struct LoopStats {
    int ticks_to_goal = -1;
    bool exact_fired = false;
    bool inheritance_fired = false;
};
LoopStats run_repair_loop(std::vector<RobotState> states, std::vector<int> order,
                          const std::vector<int>& goals, const GridView& grid, int watch,
                          int goal_cell, int max_ticks) {
    LoopStats st;
    for (int t = 0; t < max_ticks; ++t) {
        if (states[static_cast<std::size_t>(watch)].cell() == goal_cell) {
            st.ticks_to_goal = t;
            break;
        }
        // Rebuild each robot's proposed head as an FW toward its goal (a straight corridor
        // route head); a robot at its goal proposes W.
        std::vector<Act> proposed(states.size(), Act::W);
        for (std::size_t i = 0; i < states.size(); ++i) {
            const int g = goals[i];
            if (g < 0 || states[i].cell() == g) continue;
            proposed[i] = Act::FW;  // corridor is straight; the head is a forward step
        }
        RepairResult r = atlas::repair_seed(states, proposed, goals, order, grid,
                                            AgentSize{1.0f});
        if (r.telemetry.components_repaired_exact > 0) st.exact_fired = true;
        if (r.telemetry.inheritance_events > 0) st.inheritance_fired = true;
        assert_certified_fixed_point(states, r.proposed, grid);
        // Advance the fleet by the certified repaired actions.
        std::vector<atlas::AgentState> prev;
        for (const RobotState& s : states) prev.push_back(s.to_tube_state());
        const atlas::Certificate cert =
            atlas::certify(grid, prev, r.proposed, AgentSize{1.0f});
        for (std::size_t i = 0; i < states.size(); ++i) {
            const atlas::TubeState nx =
                atlas::next_state(prev[i], cert.certified[i], grid.cols);
            states[i] = RobotState::from_tube_state(nx, states[i].robot_id(), 0, 0, false);
        }
    }
    if (st.ticks_to_goal < 0 &&
        states[static_cast<std::size_t>(watch)].cell() == goal_cell) {
        st.ticks_to_goal = max_ticks;
    }
    return st;
}

// -----------------------------------------------------------------------------
// EXACT REPAIR + priority inheritance: head-on-with-side-pocket makes bounded progress.
// -----------------------------------------------------------------------------
void head_on_pocket_makes_bounded_progress() {
    const int rows = 3, cols = 5;
    std::vector<int> map = pocket_corridor_map();
    GridView gv = view_of(rows, cols, map);
    // L (robot 0, HIGH priority) at cell 6 facing east, goal cell 9 (east end).
    // R (robot 1, LOW priority) at cell 7 facing west, goal cell 5 (west end).
    // They are adjacent head-on; L cannot pass until R escapes into the pocket (cell 2).
    std::vector<RobotState> states = {rb(0, 6, atlas::kEast), rb(1, 7, atlas::kWest)};
    std::vector<int> goals = {9, 5};

    // Greedy-only (exact disabled): the static order deadlocks -- L never advances.
    {
        RepairCaps no_exact;
        no_exact.exact_max_component = 0;  // disable the exact layer
        RepairResult r = atlas::repair_seed(states, {Act::FW, Act::FW}, goals,
                                            /*order=*/{0, 1}, gv, AgentSize{1.0f}, no_exact);
        assert(r.proposed[0] == Act::W && r.proposed[1] == Act::W &&
               "greedy alone deadlocks the adjacent head-on (both wait)");
        assert(r.telemetry.components_unresolved >= 1 &&
               "greedy-only leaves the component unresolved");
    }

    // Full repair (exact enabled): L reaches its goal within a bounded number of ticks, the
    // exact search fires, and a blocker inherits priority (moves to clear).
    LoopStats st = run_repair_loop(states, /*order=*/{0, 1}, goals, gv, /*watch=*/0,
                                   /*goal_cell=*/9, /*max_ticks=*/20);
    assert(st.ticks_to_goal >= 0 && st.ticks_to_goal <= 12 &&
           "high-priority L must reach its goal within a bounded number of ticks");
    assert(st.exact_fired && "the bounded exact repair must fire on the deadlock");
    assert(st.inheritance_fired && "the blocker must inherit priority and move to clear");
    std::printf("[ok] head_on_pocket_makes_bounded_progress (ticks=%d)\n",
                st.ticks_to_goal);
}

// -----------------------------------------------------------------------------
// UNRESOLVED reporting: a pocketless head-on is reported explicitly, never silent W.
// -----------------------------------------------------------------------------
void pocketless_deadlock_is_reported_unresolved() {
    const int rows = 1, cols = 2;
    std::vector<int> map = open_map(rows, cols);  // 1x2: two cells, NO escape cell
    GridView gv = view_of(rows, cols, map);
    // Robot 0 at cell 0 east (wants cell 1), robot 1 at cell 1 west (wants cell 0). There
    // is no third cell to shuffle through, so neither can EVER move -- a true local deadlock
    // that only a global reroute (the planner's next generation) can resolve.
    std::vector<RobotState> states = {rb(0, 0, atlas::kEast), rb(1, 1, atlas::kWest)};
    std::vector<int> goals = {1, 0};
    RepairResult r = atlas::repair_seed(states, {Act::FW, Act::FW}, goals, /*order=*/{0, 1},
                                        gv, AgentSize{1.0f});
    assert(r.proposed[0] == Act::W && r.proposed[1] == Act::W &&
           "an unrepairable deadlock still emits SAFE W (never an unsafe move)");
    assert(r.telemetry.components_unresolved >= 1 &&
           "the deadlock must be REPORTED unresolved, not silently converted to W");
    assert(!r.telemetry.unresolved.empty() &&
           r.telemetry.unresolved.front().size() == 2 &&
           "the unresolved record names the two deadlocked robots");
    assert_certified_fixed_point(states, r.proposed, gv);
    std::printf("[ok] pocketless_deadlock_is_reported_unresolved\n");
}

// -----------------------------------------------------------------------------
// FAIRNESS: wait age accrues on repeated yielding and resets on a move (deliverable 4);
// the accrued age raises priority until the starved robot wins.
// -----------------------------------------------------------------------------
void fairness_ledger_prevents_starvation() {
    atlas::FairnessLedger led(2);
    // Robot 1 keeps yielding (wanted move, did not move); robot 0 keeps moving.
    for (int c = 0; c < 3; ++c) {
        led.update(/*wanted=*/{1, 1}, /*moved=*/{1, 0});
    }
    assert(led.wait_age(0) == 0 && "a robot that moves never accrues age");
    assert(led.wait_age(1) == 3 && "a repeatedly-yielding robot accrues wait age");

    // Feed the ages into the priority key: the starved robot now sorts FIRST even though it
    // shares every other term and has the larger id.
    std::vector<RobotState> states = {rb(0, 3, atlas::kEast), rb(1, 1, atlas::kSouth)};
    atlas::PriorityInputs p0, p1;
    p0.blocked_age = led.wait_age(0);  // 0
    p1.blocked_age = led.wait_age(1);  // 3
    std::vector<atlas::SeedRobotInput> inputs = {
        atlas::SeedRobotInput{std::optional<Act>(Act::FW), p0},
        atlas::SeedRobotInput{std::optional<Act>(Act::FW), p1}};
    const std::vector<int> order =
        atlas::compute_priority_order(states, inputs, atlas::FairnessConfig{});
    assert(order.front() == 1 &&
           "the older waiter (robot 1) must rank first once its age is fed in");

    // With that order the contested cell 4 goes to the previously-starved robot 1.
    const int rows = 3, cols = 3;
    std::vector<int> map = open_map(rows, cols);
    GridView gv = view_of(rows, cols, map);
    RepairResult r =
        atlas::repair_seed(states, {Act::FW, Act::FW}, {4, 4}, order, gv, AgentSize{1.0f});
    assert(r.proposed[1] == Act::FW && "the starved robot finally wins the cell");

    // And a move resets the age -- fairness rotates, it does not permanently invert.
    led.update(/*wanted=*/{1, 1}, /*moved=*/{0, 1});
    assert(led.wait_age(1) == 0 && "the age resets once the robot moves");
    std::printf("[ok] fairness_ledger_prevents_starvation\n");
}

// -----------------------------------------------------------------------------
// COMMITTED robot keeps its committed action through the repair.
// -----------------------------------------------------------------------------
void committed_robot_preserved_through_repair() {
    const int rows = 1, cols = 8;
    std::vector<int> map = open_map(rows, cols);
    GridView gv = view_of(rows, cols, map);
    // Robot 0 committed mid-FW at cell 2; robot 1 far, boundary, FW.
    std::vector<RobotState> states = {committed(0, 2, atlas::kEast, Act::FW, 1, 3),
                                      rb(1, 6, atlas::kEast)};
    std::vector<Act> proposed = {Act::FW, Act::FW};  // committed action is FW
    std::vector<int> goals = {-1, 7};
    RepairResult r = atlas::repair_seed(states, proposed, goals, {0, 1}, gv,
                                        AgentSize{1.0f});
    assert(r.proposed[0] == Act::FW &&
           "a committed robot keeps its committed action through the repair");
    assert_certified_fixed_point(states, r.proposed, gv);
    std::printf("[ok] committed_robot_preserved_through_repair\n");
}

// -----------------------------------------------------------------------------
// step 1: conflict-free prefixes are accepted in parallel (no repair needed).
// -----------------------------------------------------------------------------
void independent_prefixes_accepted_in_parallel() {
    const int rows = 1, cols = 10;
    std::vector<int> map = open_map(rows, cols);
    GridView gv = view_of(rows, cols, map);
    // Three well-separated eastbound robots: all singletons, all keep their FW.
    std::vector<RobotState> states = {rb(0, 0, atlas::kEast), rb(1, 4, atlas::kEast),
                                      rb(2, 8, atlas::kEast)};
    std::vector<Act> proposed = {Act::FW, Act::FW, Act::FW};
    std::vector<int> goals = {1, 5, 9};
    RepairResult r = atlas::repair_seed(states, proposed, goals, {0, 1, 2}, gv,
                                        AgentSize{1.0f});
    assert(r.proposed[0] == Act::FW && r.proposed[1] == Act::FW &&
           r.proposed[2] == Act::FW && "independent prefixes are accepted verbatim");
    assert(r.telemetry.components_singleton == 3 && "all three are singletons");
    assert(r.telemetry.components_conflicted == 0 && "no conflict, no repair");
    assert_certified_fixed_point(states, r.proposed, gv);
    std::printf("[ok] independent_prefixes_accepted_in_parallel\n");
}

// -----------------------------------------------------------------------------
// T4 CYCLE (recovery T4 "a small cycle that the greedy static order deadlocks") + a
// KNOWN, TESTED BOUNDARY. Four robots fill a 2x2 ring, each wanting to rotate to the next
// cell (5->6->10->9->5). There is NO vacancy, so a rotation requires all four to move
// simultaneously -- which the swept-box certificate VETOES (continuous-motion overlap of
// adjacent movers). No certified action changes any location, so the exact search (which
// needs a location-potential drop) cannot break it. R5 must therefore fail SAFE: every
// robot emits a certified W (never an unsafe move) AND the component is REPORTED unresolved
// (deliverable 5), never silently converted to endless W. Breaking this class needs a
// GLOBAL reroute (a planner generation that sends one robot the long way out of the ring),
// which is out of scope for the component-local liveness layer -- recorded here as a
// tested limitation, not a silent gap.
void rotation_cycle_is_reported_unresolved_and_safe() {
    const int rows = 4, cols = 4;
    std::vector<int> map(static_cast<std::size_t>(rows * cols), 1);  // all walls...
    for (int c : {5, 6, 9, 10}) {
        map[static_cast<std::size_t>(c)] = 0;  // ...except the central 2x2 ring
    }
    GridView gv = view_of(rows, cols, map);
    // 5(E)->6, 6(S)->10, 10(W)->9, 9(N)->5: a closed rotation with no vacancy cell.
    std::vector<RobotState> states = {rb(0, 5, atlas::kEast), rb(1, 6, atlas::kSouth),
                                      rb(2, 10, atlas::kWest), rb(3, 9, atlas::kNorth)};
    std::vector<int> goals = {6, 10, 9, 5};
    RepairResult r =
        atlas::repair_seed(states, {Act::FW, Act::FW, Act::FW, Act::FW}, goals,
                           /*order=*/{0, 1, 2, 3}, gv, AgentSize{1.0f});
    for (int k = 0; k < 4; ++k) {
        assert(r.proposed[static_cast<std::size_t>(k)] == Act::W &&
               "a no-vacancy rotation cycle fails SAFE: every robot emits certified W");
    }
    assert(r.telemetry.components_unresolved >= 1 &&
           "the rotation cycle is REPORTED unresolved (deliverable 5), never silent W");
    assert_certified_fixed_point(states, r.proposed, gv);
    std::printf("[ok] rotation_cycle_is_reported_unresolved_and_safe\n");
}

}  // namespace

// -----------------------------------------------------------------------------
// EXPIRED DEADLINE is FAIL-CLOSED: the exact tier must not START (owner 2nd review
// finding 3 -- the per-goal full-map BFS fields used to be built, and up to 255
// resolves searched, BEFORE the first deadline poll, so an already-expired call
// could still return a computed repair: busy work after the deadline).
// -----------------------------------------------------------------------------
void expired_deadline_is_fail_closed() {
    const int rows = 3, cols = 5;
    std::vector<int> map = pocket_corridor_map();
    GridView gv = view_of(rows, cols, map);
    std::vector<atlas::RobotState> states = {rb(0, 6, atlas::kEast),
                                             rb(1, 7, atlas::kWest)};
    std::vector<int> goals = {9, 5};

    // Control: with NO deadline the same single call ENTERS the exact tier (greedy
    // alone deadlocks this head-on) and computes a repair outcome.
    atlas::RepairResult on = atlas::repair_seed(states, {Act::FW, Act::FW}, goals,
                                                /*order=*/{0, 1}, gv,
                                                atlas::AgentSize{1.0f});
    assert(on.telemetry.exact_invocations >= 1 &&
           "control: the exact tier is entered without a deadline");
    assert(on.telemetry.components_repaired_exact >= 1 &&
           "control: the exact tier repairs the pocketed head-on");

    // A deadline that is ALIVE at repair_seed's own tier gates (the may_start and
    // pre-exact checks each consume one clock read) but EXPIRED by the time
    // exact_repair itself would start working. The old code never polled between
    // the gate and the work: it built every per-goal FULL-MAP BFS field and ran up
    // to 255 resolves before the first in-search poll, so it returned a COMPUTED
    // repair past the deadline (busy work -- the iron-mini busy_after_deadline=38
    // mechanism). Fail-closed means: safe all-W, zero exact repairs, the component
    // reported unresolved.
    auto reads = std::make_shared<int>(0);
    const atlas::Deadline expiring = atlas::Deadline::create(
        0, 100, 5, atlas::ClockFn([reads]() -> long long {
            ++(*reads);
            return *reads <= 2 ? 0LL : 1000000LL;  // alive at the two gates, then expired
        }));
    atlas::RepairResult off = atlas::repair_seed(states, {Act::FW, Act::FW}, goals,
                                                 /*order=*/{0, 1}, gv,
                                                 atlas::AgentSize{1.0f},
                                                 atlas::RepairCaps{}, &expiring);
    assert(off.proposed[0] == Act::W && off.proposed[1] == Act::W &&
           "expired: fail-closed all-W, never a computed repair past the deadline");
    assert(off.telemetry.components_repaired_exact == 0 &&
           "expired: zero exact repairs past the deadline");
    assert(off.telemetry.components_unresolved >= 1 &&
           "expired: the skipped component is reported unresolved, never silent");
    std::printf("[ok] expired_deadline_is_fail_closed\n");
}

int main() {
    components_split_independent_from_conflicted();
    priority_not_id_wins_the_doorway();
    head_on_pocket_makes_bounded_progress();
    expired_deadline_is_fail_closed();
    pocketless_deadlock_is_reported_unresolved();
    rotation_cycle_is_reported_unresolved_and_safe();
    fairness_ledger_prevents_starvation();
    committed_robot_preserved_through_repair();
    independent_prefixes_accepted_in_parallel();
    std::printf("liveness_repair_test: OK\n");
    return 0;
}
