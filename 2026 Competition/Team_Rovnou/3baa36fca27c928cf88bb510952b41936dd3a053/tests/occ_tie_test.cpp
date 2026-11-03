// Unit test for DPFork::OccupancyField::tie_value (occupancy-aware tie-break).
//
// LORR_OCC_TIE feeds occupancy into the guide-A* tie_breaker (NOT the cost), so
// among EQUAL-cost guide paths the search prefers the LESS-busy cell -> flow
// spreads across doors at ZERO detour cost (vs LORR_OCC which adds to cost and
// forces detours -> measured -2.9%..-5% on room). This pins the pure ordering:
// lower occupancy => lower tie_value => preferred by cmp_less_of; and the weight
// stays a tie-break (< the 0.1 forward-preference gap).
#include <cassert>

#include "../src/dp_fork/occupancy_field.h"

using DPFork::OccupancyField;

int main() {
    const double W = 0.08;  // default tie weight
    const int S = 8;        // default scale

    // idle cell -> 0; max-busy cell -> the full weight.
    assert(OccupancyField::tie_value(0, S, W) == 0.0);
    assert(OccupancyField::tie_value(S, S, W) == W);

    // ORDERING (the whole point): a less-busy cell must get a STRICTLY lower
    // tie_value than a busier one, so cmp_less_of routes through the quiet door.
    assert(OccupancyField::tie_value(1, S, W) < OccupancyField::tie_value(5, S, W));
    assert(OccupancyField::tie_value(2, S, W) < OccupancyField::tie_value(3, S, W));

    // monotonic, bounded in [0, weight].
    double prev = -1.0;
    for (int occ = 0; occ <= S; ++occ) {
        double v = OccupancyField::tie_value(occ, S, W);
        assert(v > prev);            // strictly increasing in occupancy
        assert(v >= 0.0 && v <= W);  // bounded by the weight
        prev = v;
    }

    // stays a TIE-BREAK: max contribution (W=0.08) < the 0.1 forward-preference
    // gap, so occupancy never overrides straight-vs-turn (no added turns).
    assert(OccupancyField::tie_value(S, S, W) < 0.1);

    // over-range occupancy clamps to the weight (never explodes the tie_breaker).
    assert(OccupancyField::tie_value(999, S, W) == W);

    // disabled/degenerate inputs are safe no-ops (return 0).
    assert(OccupancyField::tie_value(5, 0, W) == 0.0);    // scale 0
    assert(OccupancyField::tie_value(5, S, 0.0) == 0.0);  // weight 0
    assert(OccupancyField::tie_value(-3, S, W) == 0.0);   // negative occ clamps to 0

    // weight clamp keeps it under the forward-preference gap even if mis-set.
    assert(OccupancyField::tie_weight_cfg() >= 0.0 &&
           OccupancyField::tie_weight_cfg() <= 0.099);

    return 0;
}
