// RED -- A1 (part 1). Replay a real Atlas Route into A0's ProfileSteps, reusing the ONE motion rule.
// Framework-FREE: stdlib + atlas headers only.
//
// A0 owns the profile semantics but deliberately does not replay a Route. This adapter does, and it
// reuses core/orientation.h (forward_delta / CR / CCR) -- the SAME rule route_cells.h and
// OrientedAStar walk -- so the profile's edges can never drift from the route the planner actually
// found. It differs from route_cells only in that it PRESERVES rotations as zero-edge steps, because
// a rotation advances the profile clock and route_cells drops it.
#include <cstdio>
#include <vector>

#include "core/action.h"    // Act, RouteAction
#include "core/robot_state.h"
#include "route/route.h"
#include "schedule/route_profile_adapter.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::Act;
using atlas::ProfileStep;
using atlas::Route;
using atlas::RouteAction;
using atlas::route_to_profile_steps;

// Orientation convention (core/orientation.h): 0=E,1=S,2=W,3=N; forward_delta(E)=+1, (S)=+cols.
Route straight_east(int start_cell, int cols, int moves) {
    std::vector<RouteAction> acts;
    for (int i = 0; i < moves; ++i) acts.push_back(RouteAction::motion(Act::FW));
    return Route(start_cell, /*ori=E*/ 0, start_cell + moves, /*cost*/ moves * 3, std::nullopt,
                 std::move(acts));
}

void test_a_straight_east_run_is_all_move_steps() {
    const int cols = 8;
    const Route r = straight_east(/*start*/ 0, cols, /*moves*/ 3);  // 0 -> 1 -> 2 -> 3
    const std::vector<ProfileStep> steps = route_to_profile_steps(r, /*rows*/ 8, cols);
    check(steps.size() == 3, "three FW actions become three move steps");
    check(steps[0].is_move && steps[0].from_cell == 0 && steps[0].to_cell == 1, "0->1");
    check(steps[1].from_cell == 1 && steps[1].to_cell == 2, "1->2, using forward_delta(E)=+1");
    check(steps[2].to_cell == 3, "and lands on the errand cell 3");
}

void test_a_rotation_is_a_zero_edge_step_that_still_advances() {
    // Start facing East (0) but need to go South: CR turns E->S, then FW moves +cols.
    const int cols = 8;
    std::vector<RouteAction> acts{RouteAction::motion(Act::CR), RouteAction::motion(Act::FW)};
    const Route r(/*start*/ 0, /*ori=E*/ 0, /*goal*/ cols, /*cost*/ 6, std::nullopt, std::move(acts));
    const std::vector<ProfileStep> steps = route_to_profile_steps(r, /*rows*/ 8, cols);
    check(steps.size() == 2, "a CR and an FW are two steps");
    check(!steps[0].is_move && steps[0].from_cell == 0 && steps[0].to_cell == 0,
          "the CR keeps the cell -- it is a zero-edge step, but A0 will still charge it d ticks");
    check(steps[1].is_move && steps[1].from_cell == 0 && steps[1].to_cell == cols,
          "and AFTER the rotation the FW goes SOUTH (+cols), proving the rotation was applied to the "
          "orientation before the move -- the same rule OrientedAStar replayed to find this route");
}

void test_ccr_turns_the_other_way() {
    // Facing East (0), CCR -> North (3), FW moves -cols. Start below the top row so it is legal.
    const int cols = 8;
    const int start = 2 * cols;  // row 2
    std::vector<RouteAction> acts{RouteAction::motion(Act::CCR), RouteAction::motion(Act::FW)};
    const Route r(start, /*ori=E*/ 0, start - cols, 6, std::nullopt, std::move(acts));
    const std::vector<ProfileStep> steps = route_to_profile_steps(r, 8, cols);
    check(steps.size() == 2 && steps[1].to_cell == start - cols,
          "CCR turns East->North, so the FW goes -cols: the adapter reuses the CCR rule, it does not "
          "guess a direction");
}

void test_a_wait_hint_is_not_a_spatial_step() {
    const int cols = 8;
    std::vector<RouteAction> acts{RouteAction::wait_hint(), RouteAction::motion(Act::FW)};
    const Route r(0, 0, 1, 3, std::nullopt, std::move(acts));
    const std::vector<ProfileStep> steps = route_to_profile_steps(r, 8, cols);
    check(steps.size() == 1 && steps[0].is_move,
          "a planner W is a TEMPORAL hint, not a route edge; only the FW becomes a step. (A route to "
          "an errand carries motions, but the adapter must not turn a hint into a spatial edge)");
}

void test_an_empty_route_yields_no_steps() {
    const Route r(5, 0, 5, 0, std::nullopt, {});
    check(route_to_profile_steps(r, 8, 8).empty(), "no actions, no steps -- the robot is at its errand");
}

}  // namespace

int main() {
    test_a_straight_east_run_is_all_move_steps();
    test_a_rotation_is_a_zero_edge_step_that_still_advances();
    test_ccr_turns_the_other_way();
    test_a_wait_hint_is_not_a_spatial_step();
    test_an_empty_route_yields_no_steps();

    if (failures != 0) {
        std::printf("route_profile_adapter_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("route_profile_adapter_test: OK\n");
    return 0;
}
