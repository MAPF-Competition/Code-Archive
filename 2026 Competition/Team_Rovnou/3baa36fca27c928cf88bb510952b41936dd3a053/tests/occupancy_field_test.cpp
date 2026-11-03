// Unit test for src/dp_fork/occupancy_field.h -- static per-cell occupancy
// penalty (the FW all_vertex_flow term, baked offline). Pure logic, no
// framework headers; compiled standalone (own test-standalone line).
#include <cassert>
#include <cstdio>
#include <vector>

#include "../src/dp_fork/occupancy_field.h"

using DPFork::Lacam::Grid;
using DPFork::Lacam::make_occupancy_field;
using DPFork::Lacam::sample_edge_usage;

namespace {

// 5x7 grid split into a left room (cols 0-2) and a right room (cols 4-6) by a
// wall at col 3 with a SINGLE gap at (2,3): every cross-room shortest path must
// pass through the gap, so it is the busiest cell -- the occupancy penalty must
// peak there and stay low at the dead-end corners.
void test_bottleneck_is_hottest() {
    const int R = 5, C = 7;
    Grid g(R, C);
    for (int r = 0; r < R; ++r)
        if (r != 2) g.set_wall(r * C + 3);  // wall col 3 except the gap row
    const int gap = 2 * C + 3;
    assert(g.is_free(gap));

    const std::vector<int> occ =
        make_occupancy_field(g, /*samples=*/3000, /*scale=*/8);
    const int corner_l = 0 * C + 0;
    const int corner_r = 0 * C + 6;
    assert(occ[gap] > 0);              // the gap carries real traffic
    assert(occ[gap] > occ[corner_l]);  // corners are dead-ends
    assert(occ[gap] > occ[corner_r]);
}

void test_determinism() {
    Grid g(8, 8);
    const std::vector<int> a = make_occupancy_field(g, 2000, 8, 12345u);
    const std::vector<int> b = make_occupancy_field(g, 2000, 8, 12345u);
    assert(a == b);
}

void test_open_center_busier_than_corner() {
    Grid g(9, 9);  // fully open: the center has higher betweenness than corners
    const std::vector<int> occ = make_occupancy_field(g, 4000, 8);
    const int center = 4 * 9 + 4;
    const int corner = 0;
    assert(occ[center] >= occ[corner]);
    // penalty is bounded by scale (squared ratio in [0,1]).
    for (int v : occ) assert(v >= 0 && v <= 8);
}

void test_scale_zero_disables() {
    Grid g(6, 6);
    const std::vector<int> occ = make_occupancy_field(g, 1000, /*scale=*/0);
    for (int v : occ) assert(v == 0);
}

void test_sampler_credits_edges() {
    // The shared sampler must credit at least one directed edge on a connected
    // open grid (sanity: occupancy reuses this estimate).
    Grid g(5, 5);
    const std::vector<long long> u = sample_edge_usage(g, 500, 7u);
    long long total = 0;
    for (long long x : u) total += x;
    assert(total > 0);
}

}  // namespace

int main() {
    test_bottleneck_is_hottest();
    test_determinism();
    test_open_center_busier_than_corner();
    test_scale_zero_disables();
    test_sampler_credits_edges();
    std::printf("occupancy_field_test: ok\n");
    return 0;
}
