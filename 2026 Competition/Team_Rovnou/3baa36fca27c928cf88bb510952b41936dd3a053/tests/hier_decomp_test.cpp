// Unit test for the articulation-point hierarchical map decomposition
// (src/dp_fork/hier_decomp.h). NOVEL_ARCHITECTURE_PROPOSALS.md Section 5.3.
//
// The decomposition's contract: a one-wide bridge cell (and its neighbours, the
// only cells touching the bridge) are cut vertices; removing them splits the
// map into biconnected regions; a 2-connected ring/open block has NO cut
// vertex; and the coarse route across a bridge crosses exactly the two regions
// it joins. The iterative DFS must give the same answer as a textbook Tarjan.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "hier_decomp.h"

namespace H = DPFork::Hier;

// A 5x5 map with column 2 walled except the middle cell (2,2)=12, so 12 is the
// sole bridge between the left (cols 0-1) and right (cols 3-4) blocks.
static std::vector<std::uint8_t> bridge_map() {
    std::vector<std::uint8_t> w(25, 1);
    for (int cell : {2, 7, 17, 22}) w[cell] = 0;  // wall col 2 except row 2
    return w;
}

static void test_bridge_articulation() {
    auto w = bridge_map();
    H::Decomp d = H::decompose(5, 5, w);
    // The bridge and the two cells feeding it are cut vertices.
    assert(d.is_articulation[12] == 1);
    assert(d.is_articulation[11] == 1);
    assert(d.is_articulation[13] == 1);
    assert(d.num_articulation == 3);
    // Exactly two biconnected regions, and the two blocks are in different ones.
    assert(d.num_regions == 2);
    assert(d.region[0] >= 0 && d.region[4] >= 0);
    assert(d.region[0] != d.region[4]);
    // A plain interior cell of a block is NOT a cut vertex.
    assert(d.is_articulation[0] == 0);
    std::printf("  bridge_articulation: OK\n");
}

static void test_bridge_route() {
    auto w = bridge_map();
    H::Decomp d = H::decompose(5, 5, w);
    // Coarse route from a left cell to a right cell crosses exactly two regions,
    // even though the portals (11-12-13) form a chain between them.
    std::vector<int> route = H::abstract_route(d, w, 0, 4);
    assert(route.size() == 2);
    assert(route.front() == d.region[0]);
    assert(route.back() == d.region[4]);
    assert(route.front() != route.back());
    std::printf("  bridge_route: OK\n");
}

// A 3x3 ring (centre walled): an 8-cycle has no cut vertex and one region.
static void test_ring_no_articulation() {
    std::vector<std::uint8_t> w(9, 1);
    w[4] = 0;  // wall the centre
    H::Decomp d = H::decompose(3, 3, w);
    assert(d.num_articulation == 0);
    assert(d.num_regions == 1);
    std::vector<int> route = H::abstract_route(d, w, 0, 2);
    assert(route.size() == 1);  // same region
    std::printf("  ring_no_articulation: OK\n");
}

// A fully-open 4x4 block is 2-connected: no cut vertex, one region.
static void test_open_block() {
    std::vector<std::uint8_t> w(16, 1);
    H::Decomp d = H::decompose(4, 4, w);
    assert(d.num_articulation == 0);
    assert(d.num_regions == 1);
    std::printf("  open_block: OK\n");
}

// A 1x5 corridor is a path: the three interior cells are cut vertices, the two
// endpoints are not, and removing the interior splits it into two singletons.
static void test_thin_corridor() {
    std::vector<std::uint8_t> w(5, 1);
    H::Decomp d = H::decompose(1, 5, w);
    assert(d.num_articulation == 3);
    assert(d.is_articulation[0] == 0 && d.is_articulation[4] == 0);
    assert(d.is_articulation[1] == 1 && d.is_articulation[2] == 1 &&
           d.is_articulation[3] == 1);
    assert(d.num_regions == 2);
    std::vector<int> route = H::abstract_route(d, w, 0, 4);
    assert(!route.empty());
    assert(route.front() != route.back());
    std::printf("  thin_corridor: OK\n");
}

static void test_determinism() {
    auto w = bridge_map();
    H::Decomp a = H::decompose(5, 5, w);
    H::Decomp b = H::decompose(5, 5, w);
    assert(a.num_regions == b.num_regions);
    assert(a.num_articulation == b.num_articulation);
    for (std::size_t i = 0; i < a.region.size(); ++i)
        assert(a.region[i] == b.region[i] &&
               a.is_articulation[i] == b.is_articulation[i]);
    std::printf("  determinism: OK\n");
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "gates_off") == 0) {
        assert(!H::enabled());
        std::printf("  gates_off: OK\n");
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "gates_on") == 0) {
        assert(H::enabled());
        std::printf("  gates_on: OK\n");
        return 0;
    }
    test_bridge_articulation();
    test_bridge_route();
    test_ring_no_articulation();
    test_open_block();
    test_thin_corridor();
    test_determinism();
    std::printf("hier_decomp: ALL OK\n");
    return 0;
}
