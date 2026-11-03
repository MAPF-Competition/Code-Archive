#pragma once
// atlas::route_cells -- the CELL PATH a Route walks.
//
// A Route is an oriented ACTION list (FW/CR/CCR from a start pose). The joint layer's
// RouteGuide needs the SPATIAL path it traces: the cells the robot will stand on, in
// order, errand last. Rotations keep the cell and only turn, so only FW appends.
//
// Framework-FREE: standard library + atlas headers only.
#include <vector>

#include "core/action.h"       // Act, RouteAction, is_motion
#include "core/orientation.h"  // forward_delta, forward_legal
#include "route/route.h"       // Route

namespace atlas {

// The cells `route` stands on, starting at its post-commit boundary. A route with no
// forward motion yields the single start cell. Returns empty only for a route whose
// start is off the map.
inline std::vector<int> route_cells(const Route& route, int rows, int cols) {
    std::vector<int> cells;
    int cell = route.start_cell();
    int ori = route.start_orientation();
    const int n = rows * cols;
    if (cell < 0 || cell >= n) return cells;
    cells.push_back(cell);
    for (const RouteAction& ra : route.actions()) {
        if (!ra.is_motion()) continue;  // a wait hint is temporal, not a spatial edge
        const Act a = ra.action();
        if (a == Act::CR) {
            ori = (ori + 1) % 4;
        } else if (a == Act::CCR) {
            ori = (ori + 3) % 4;
        } else if (a == Act::FW) {
            if (!forward_legal(cell, ori, rows, cols)) break;
            cell += forward_delta(ori, cols);
            if (cell < 0 || cell >= n) break;
            cells.push_back(cell);
        }
    }
    return cells;
}

}  // namespace atlas
