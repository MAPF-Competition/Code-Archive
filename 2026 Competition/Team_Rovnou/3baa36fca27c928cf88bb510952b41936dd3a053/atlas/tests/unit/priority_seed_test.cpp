// Framework-free unit tests for the A3 one-action certified joint seed (node J1;
// PLANNER_JOINT_SEARCH 5). Standard library + atlas headers only. Linked against
// priority_seed.cpp. Covers, RED-first:
//   * the priority key is a deterministic total order (no ties that flip);
//   * a committed robot keeps its committed action (never rerouted);
//   * an unassigned / route-missing / known-delayed robot gets W;
//   * an assigned boundary robot proposes exactly its route's first action;
//   * the published action vector equals the certificate output;
//   * predicted states equal next_state applied to the certified actions;
//   * the R1 -> J1 bridge (a real OrientedAStar Route head drives the seed);
//   * ActionVisit identity/order and plan_digest determinism.
#include <cassert>
#include <cstdio>
#include <optional>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/certificate.h"
#include "exec/resolution_kernel.h"
#include "geom/action_tube.h"
#include "geom/box_motion.h"
#include "joint/action_visit.h"
#include "joint/priority_seed.h"
#include "map/map_view.h"
#include "map/oriented_topology.h"
#include "route/oriented_astar.h"
#include "route/route.h"
#include "route/route_request.h"

using atlas::Act;
using atlas::AgentSize;
using atlas::GridView;
using atlas::PriorityInputs;
using atlas::RobotState;
using atlas::SeedRobotInput;

namespace {

std::vector<int> open_map(int rows, int cols) {
    return std::vector<int>(static_cast<std::size_t>(rows * cols), 0);
}

GridView view_of(int rows, int cols, const std::vector<int>& map) {
    return GridView{rows, cols, &map};
}

// A boundary robot: no committed action, counter idle.
RobotState boundary(int id, int cell, int ori, int d = 3, int tick = 0) {
    return RobotState(id, cell, ori, Act::NA, 0, d, 0, 0, false, tick);
}
// A mid-action committed robot: `count` ticks of `act` already elapsed.
RobotState committed(int id, int cell, int ori, Act act, int count, int d = 3) {
    return RobotState(id, cell, ori, act, count, d, 0, 0, false, 0);
}
// A delayed boundary robot.
RobotState delayed(int id, int cell, int ori, int d = 3) {
    return RobotState(id, cell, ori, Act::NA, 0, d, 1, 5, true, 0);
}

SeedRobotInput head(Act a) { return SeedRobotInput{std::optional<Act>(a), {}}; }
SeedRobotInput no_head() { return SeedRobotInput{std::nullopt, {}}; }

// -----------------------------------------------------------------------------
// priority key: a deterministic total order that rotates by tick for fairness.
// -----------------------------------------------------------------------------
void priority_key_is_deterministic_total_order() {
    const int n = 6;
    // Six robots, IDENTICAL middle terms, distinct ids -> ties resolved only by the
    // fairness epoch and the robot id.
    std::vector<RobotState> at0, at8;
    std::vector<SeedRobotInput> inputs;
    for (int i = 0; i < n; ++i) {
        at0.push_back(boundary(i, i, atlas::kEast, 3, /*tick=*/0));
        at8.push_back(boundary(i, i, atlas::kEast, 3, /*tick=*/8));  // one period later
        inputs.push_back(no_head());
    }
    atlas::FairnessConfig fair;  // period 8, modulus derived from robot count (6)

    const std::vector<int> o0a = atlas::compute_priority_order(at0, inputs, fair);
    const std::vector<int> o0b = atlas::compute_priority_order(at0, inputs, fair);
    assert(o0a == o0b && "priority order must be deterministic run-to-run");
    assert(static_cast<int>(o0a.size()) == n);

    // A permutation of all fleet positions (total order: every robot ranked once).
    std::vector<char> seen(n, 0);
    for (int p : o0a) {
        assert(p >= 0 && p < n);
        assert(!seen[p] && "priority order must be a permutation (no repeats)");
        seen[p] = 1;
    }

    // Strictly ordered: each adjacent pair is strictly less by the key, so no two
    // robots share an unbroken tie that could flip.
    for (int i = 0; i + 1 < n; ++i) {
        const atlas::PriorityKey a =
            atlas::priority_key(at0[o0a[i]], inputs[o0a[i]].priority, fair, n);
        const atlas::PriorityKey b =
            atlas::priority_key(at0[o0a[i + 1]], inputs[o0a[i + 1]].priority, fair, n);
        assert(a < b && "priority keys must form a strict ascending order");
        assert(!(b < a) && "priority order must be antisymmetric");
    }

    // Fairness rotation: at tick 0 the tie-front is robot 0; one period later the
    // epoch rotates and a different robot leads -- low ids are not permanently
    // starved -- yet the order is still a total permutation.
    const std::vector<int> o8 = atlas::compute_priority_order(at8, inputs, fair);
    assert(o0a.front() == 0 && "at tick 0 the fairness epoch leads with robot 0");
    assert(o8.front() != o0a.front() &&
           "the fairness epoch must rotate the tie-front across a period");
    std::vector<char> seen8(n, 0);
    for (int p : o8) {
        assert(p >= 0 && p < n && !seen8[p]);
        seen8[p] = 1;
    }
    std::printf("[ok] priority_key_is_deterministic_total_order\n");
}

// -----------------------------------------------------------------------------
// committed robot keeps its committed action (never rerouted).
// -----------------------------------------------------------------------------
void committed_robot_keeps_committed_action() {
    const int rows = 1, cols = 8;
    std::vector<int> map = open_map(rows, cols);
    GridView gv = view_of(rows, cols, map);

    // Committed FW mid-action on an open lane; the input head deliberately says CCR
    // to prove the seed IGNORES the route head for a committed robot and never
    // substitutes a different spatial action.
    std::vector<RobotState> states = {committed(0, 2, atlas::kEast, Act::FW, 1, 3)};
    std::vector<SeedRobotInput> inputs = {head(Act::CCR)};

    atlas::SeedResult r =
        atlas::build_priority_seed(7, states, inputs, gv, AgentSize{1.0f});
    const atlas::PlanGeneration& g = r.generation;
    assert(g.proposed_actions().size() == 1);
    assert(g.proposed_actions()[0] == Act::FW &&
           "committed robot must propose its committed action, not the route head");
    assert(g.certified_actions()[0] == Act::FW &&
           "an unobstructed committed FW is certified to continue");
    assert(g.certified_actions()[0] != Act::CCR &&
           "the seed must never reroute a committed robot to a different motion");
    std::printf("[ok] committed_robot_keeps_committed_action\n");
}

// -----------------------------------------------------------------------------
// unassigned / route-missing / known-delayed -> W.
// -----------------------------------------------------------------------------
void idle_and_delayed_robots_wait() {
    const int rows = 1, cols = 8;
    std::vector<int> map = open_map(rows, cols);
    GridView gv = view_of(rows, cols, map);

    std::vector<RobotState> states = {
        boundary(0, 0, atlas::kEast),  // unassigned: no route head
        delayed(1, 4, atlas::kEast),   // known delay, even though a head is offered
    };
    std::vector<SeedRobotInput> inputs = {
        no_head(),
        head(Act::FW),  // ignored: the robot is in a known delay
    };
    atlas::SeedResult r =
        atlas::build_priority_seed(1, states, inputs, gv, AgentSize{1.0f});
    const atlas::PlanGeneration& g = r.generation;
    assert(g.proposed_actions()[0] == Act::W && "unassigned robot must wait");
    assert(g.certified_actions()[0] == Act::W);
    assert(g.proposed_actions()[1] == Act::W && "known-delayed robot must wait");
    assert(g.certified_actions()[1] == Act::W);
    std::printf("[ok] idle_and_delayed_robots_wait\n");
}

// -----------------------------------------------------------------------------
// assigned boundary robot proposes exactly its route's first action.
// -----------------------------------------------------------------------------
void boundary_robot_proposes_route_head() {
    const int rows = 1, cols = 8;
    std::vector<int> map = open_map(rows, cols);
    GridView gv = view_of(rows, cols, map);

    // Two well-separated boundary robots, one wanting FW, one wanting a turn. No
    // interaction, so each keeps its head.
    std::vector<RobotState> states = {
        boundary(0, 0, atlas::kEast),
        boundary(1, 5, atlas::kEast),
    };
    std::vector<SeedRobotInput> inputs = {head(Act::FW), head(Act::CR)};
    atlas::SeedResult r =
        atlas::build_priority_seed(2, states, inputs, gv, AgentSize{1.0f});
    const atlas::PlanGeneration& g = r.generation;
    assert(g.proposed_actions()[0] == Act::FW &&
           "boundary robot must propose its route's first action (FW)");
    assert(g.certified_actions()[0] == Act::FW);
    assert(g.proposed_actions()[1] == Act::CR &&
           "boundary robot must propose its route's first action (CR)");
    assert(g.certified_actions()[1] == Act::CR &&
           "an in-place rotation is always certifiable");
    std::printf("[ok] boundary_robot_proposes_route_head\n");
}

// -----------------------------------------------------------------------------
// published action vector equals the certificate output (no uncertified escapes).
// -----------------------------------------------------------------------------
void published_vector_equals_certificate() {
    // A packed same-direction train plus a head-on pair, so some requests are
    // demoted -- the certified vector must still be an independently re-derivable
    // resolver fixed point, and must equal certify(proposed).
    const int rows = 1, cols = 6;
    std::vector<int> map = open_map(rows, cols);
    GridView gv = view_of(rows, cols, map);

    std::vector<RobotState> states = {
        boundary(0, 0, atlas::kEast),  // 0 -> 1
        boundary(1, 1, atlas::kEast),  // 1 -> 2
        boundary(2, 4, atlas::kWest),  // 4 -> 3
        boundary(3, 3, atlas::kEast),  // 3 -> 4  (head-on with robot 2)
    };
    std::vector<SeedRobotInput> inputs = {head(Act::FW), head(Act::FW),
                                          head(Act::FW), head(Act::FW)};
    atlas::SeedResult r =
        atlas::build_priority_seed(9, states, inputs, gv, AgentSize{1.0f});
    const atlas::PlanGeneration& g = r.generation;

    // 1) certified == certify(proposed): the published executable vector is exactly
    //    what the certifier grants for the proposed request.
    std::vector<atlas::AgentState> prev;
    for (const RobotState& s : states) prev.push_back(s.to_tube_state());
    const atlas::Certificate cert =
        atlas::certify(gv, prev, g.proposed_actions(), AgentSize{1.0f});
    assert(cert.certified == g.certified_actions() &&
           "certified_actions must equal certify(proposed)");

    // 2) the certified vector is a verified resolver fixed point: resolving it
    //    changes nothing, so no uncertified action escaped.
    const atlas::KernelResult again =
        atlas::resolve(gv, prev, g.certified_actions(), AgentSize{1.0f});
    assert(again.decided == g.certified_actions() &&
           "the published vector must be a resolver fixed point");
    std::printf("[ok] published_vector_equals_certificate\n");
}

// -----------------------------------------------------------------------------
// predicted states equal next_state applied to the certified actions.
// -----------------------------------------------------------------------------
void predicted_states_follow_certified_actions() {
    const int rows = 3, cols = 3;
    std::vector<int> map = open_map(rows, cols);
    GridView gv = view_of(rows, cols, map);

    std::vector<RobotState> states = {
        committed(0, 4, atlas::kEast, Act::FW, 1, 3),  // mid-FW at centre
        boundary(1, 0, atlas::kSouth),                 // wants to turn/advance
        delayed(2, 8, atlas::kNorth),                  // paused
    };
    std::vector<SeedRobotInput> inputs = {head(Act::FW), head(Act::CR), head(Act::FW)};
    atlas::SeedResult r =
        atlas::build_priority_seed(3, states, inputs, gv, AgentSize{1.0f});
    const atlas::PlanGeneration& g = r.generation;

    for (int i = 0; i < g.robot_count(); ++i) {
        const atlas::TubeState next =
            atlas::next_state(states[i].to_tube_state(), g.certified_actions()[i], cols);
        const RobotState expected = RobotState::from_tube_state(
            next, states[i].robot_id(), states[i].delay_min(), states[i].delay_max(),
            states[i].in_delay());
        assert(g.predicted_states()[i] == expected &&
               "predicted state must equal next_state(prev, certified action)");
    }
    std::printf("[ok] predicted_states_follow_certified_actions\n");
}

// -----------------------------------------------------------------------------
// R1 -> J1 bridge: a real OrientedAStar Route drives the seed via its head.
// -----------------------------------------------------------------------------
void real_route_head_drives_the_seed() {
    const int rows = 1, cols = 5;
    std::vector<int> map = open_map(rows, cols);
    atlas::MapView mv = atlas::MapView::validated(rows, cols, map);
    atlas::OrientedTopology topo = atlas::OrientedTopology::build(mv);
    atlas::OrientedAStar astar(topo);

    // Robot at cell 0 facing east, goal cell 3: R1 returns a straight FW route.
    RobotState start = boundary(0, 0, atlas::kEast);
    atlas::RouteRequest req(start, /*goal_cell=*/3);
    atlas::RouteResult rr = astar.find_route(req);
    assert(rr.status == atlas::RouteStatus::Found && rr.route.has_value());
    assert(!rr.route->actions().empty() && "a straight route has a first action");
    const Act r1_head = rr.route->actions().front().action();
    assert(r1_head == Act::FW);

    GridView gv = view_of(rows, cols, map);
    std::vector<RobotState> states = {start};
    std::vector<SeedRobotInput> inputs = {head(r1_head)};  // head extracted from R1
    atlas::SeedResult r =
        atlas::build_priority_seed(5, states, inputs, gv, AgentSize{1.0f});
    assert(r.generation.proposed_actions()[0] == r1_head &&
           "the seed must consume the real R1 route head");
    assert(r.generation.certified_actions()[0] == Act::FW);
    std::printf("[ok] real_route_head_drives_the_seed\n");
}

// -----------------------------------------------------------------------------
// ActionVisit identity/order and plan_digest determinism.
// -----------------------------------------------------------------------------
void action_visit_and_digest() {
    const atlas::ActionVisit a(5, 2, 0);
    const atlas::ActionVisit b(5, 2, 0);
    const atlas::ActionVisit c(5, 3, 0);
    assert(a == b && "same triple -> equal visit id");
    assert(a != c);
    assert(a < c && "lexicographic order on (generation, robot, index)");
    assert(atlas::ActionVisit(4, 9, 9) < atlas::ActionVisit(5, 0, 0) &&
           "generation dominates the order");

    // A PlanGeneration mints robot r's stable visit as (generation, r, 0).
    std::vector<RobotState> predicted = {
        RobotState(0, 1, atlas::kEast, Act::NA, 0, 3, 0, 0, false, 1),
        RobotState(1, 4, atlas::kEast, Act::NA, 0, 3, 0, 0, false, 1),
    };
    atlas::PlanGeneration g(11, {Act::FW, Act::W}, {Act::FW, Act::W},
                            std::move(predicted),
                            atlas::plan_digest(11, {Act::FW, Act::W}));
    assert(g.visit_of(1) == atlas::ActionVisit(11, 1, 0));

    // plan_digest: deterministic, and sensitive to generation and to any action.
    const std::uint64_t d1 = atlas::plan_digest(11, {Act::FW, Act::W});
    const std::uint64_t d2 = atlas::plan_digest(11, {Act::FW, Act::W});
    const std::uint64_t d3 = atlas::plan_digest(12, {Act::FW, Act::W});
    const std::uint64_t d4 = atlas::plan_digest(11, {Act::FW, Act::FW});
    assert(d1 == d2 && "plan_digest is deterministic");
    assert(d1 != d3 && "plan_digest separates generations");
    assert(d1 != d4 && "plan_digest distinguishes a changed action (including waits)");
    assert(g.digest() == d1);
    std::printf("[ok] action_visit_and_digest\n");
}

}  // namespace

int main() {
    priority_key_is_deterministic_total_order();
    committed_robot_keeps_committed_action();
    idle_and_delayed_robots_wait();
    boundary_robot_proposes_route_head();
    published_vector_equals_certificate();
    predicted_states_follow_certified_actions();
    real_route_head_drives_the_seed();
    action_visit_and_digest();
    std::printf("priority_seed_test: OK\n");
    return 0;
}
