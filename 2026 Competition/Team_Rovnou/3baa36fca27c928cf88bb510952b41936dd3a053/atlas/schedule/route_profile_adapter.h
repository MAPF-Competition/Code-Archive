#pragma once
// ROUTE -> PROFILE STEPS (A1, part 1). Framework-FREE: stdlib + atlas headers only.
//
// A0 owns the profile semantics but does not replay a Route; this bridges the two. It reuses
// core/orientation.h (forward_delta / CR / CCR) -- the SAME motion rule route_cells.h walks and
// OrientedAStar replayed to find the route -- so a profile's edges can never drift from the route
// the planner actually chose. It differs from route_cells only by PRESERVING rotations as zero-edge
// steps: a rotation advances the profile clock (A0 charges it d ticks) while crossing no edge, and
// route_cells drops it because the RouteGuide needs only the cell path.
#include <vector>

#include "core/action.h"        // Act, RouteAction
#include "core/orientation.h"   // forward_delta, forward_legal
#include "route/route.h"        // Route
#include "schedule/assignment_route_profile.h"  // ProfileStep

namespace atlas {

// The ProfileSteps a Route walks from its post-commit boundary: one move step per FW (from cell to
// forward cell), one zero-edge step per CR/CCR (cell unchanged, orientation turned). Wait hints are
// temporal and produce no step. Stops if a forward move would leave the map (a malformed route).
inline std::vector<ProfileStep> route_to_profile_steps(const Route& route, int rows, int cols) {
    std::vector<ProfileStep> steps;
    int cell = route.start_cell();
    int ori = route.start_orientation();
    const int n = rows * cols;
    if (cell < 0 || cell >= n) return steps;
    for (const RouteAction& ra : route.actions()) {
        if (!ra.is_motion()) continue;  // a planner W is a temporal hint, not a spatial edge
        const Act a = ra.action();
        if (a == Act::CR) {
            ori = (ori + 1) % 4;
            steps.push_back(ProfileStep{/*is_move=*/false, cell, cell});
        } else if (a == Act::CCR) {
            ori = (ori + 3) % 4;
            steps.push_back(ProfileStep{/*is_move=*/false, cell, cell});
        } else {  // FW
            if (!forward_legal(cell, ori, rows, cols)) break;
            const int to = cell + forward_delta(ori, cols);
            if (to < 0 || to >= n) break;
            steps.push_back(ProfileStep{/*is_move=*/true, cell, to});
            cell = to;
        }
    }
    return steps;
}

}  // namespace atlas
