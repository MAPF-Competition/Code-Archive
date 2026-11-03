// RED-first unit test for the exact all-pairs distance oracle
// (docs/MAP_ROOT_STRATEGY.md orz P0). Pure logic over a synthetic grid — no
// framework deps. Build -UNDEBUG so asserts are live.
#include <cassert>
#include <cstdlib>
#include <string>
#include <vector>

#include "../src/dp_fork/allpairs_oracle.h"

using namespace DPFork::AllPairs;

int main() {
    // gate: default OFF; on/1 enable
    unsetenv("LORR_ALLPAIRS");
    assert(!parse_on(std::getenv("LORR_ALLPAIRS")));
    setenv("LORR_ALLPAIRS", "on", 1);
    assert(parse_on(std::getenv("LORR_ALLPAIRS")));

    // triangular index: uint64, unique, symmetric convention (hi,lo)
    assert(tri_idx(0, 0) == 0);
    assert(tri_idx(1, 0) == 1);
    assert(tri_idx(1, 1) == 2);
    assert(tri_idx(2, 0) == 3);
    // no uint32 overflow at orz scale: W=96603 last index ~4.67e9
    const std::uint64_t W = 96603;
    assert(tri_idx(W - 1, W - 1) == W * (W + 1) / 2 - 1);
    assert(tri_idx(W - 1, W - 1) > 0xFFFFFFFFull);  // would wrap in uint32

    // 4x4 grid, one wall at (1,1): '.' free, '@' wall
    //   . . . .
    //   . @ . .
    //   . . . .
    //   . . . .
    std::vector<char> g(16, '.');
    g[1 * 4 + 1] = '@';
    State st;
    build(st, 4, 4, [&](int c) { return g[c] == '@'; }, 2);
    assert(st.ready);
    assert(st.W == 15);
    // distance (0,0)->(0,3) = 3; (0,0)->(2,2) detours around wall = 4
    assert(query(st, 0, 3) == 3);
    assert(query(st, 0, 2 * 4 + 2) == 4);
    // symmetry + self
    assert(query(st, 2 * 4 + 2, 0) == 4);
    assert(query(st, 5, 5) == -1);  // wall cell
    assert(query(st, 0, 0) == 0);

    // unreachable component -> kUnreach sentinel per build, query returns -1
    std::vector<char> g2(9, '.');
    g2[1] = g2[4] = g2[7] = '@';  // vertical wall splits 3x3
    State st2;
    build(st2, 3, 3, [&](int c) { return g2[c] == '@'; }, 1);
    assert(query(st2, 0, 2) == -1);   // across the wall
    assert(query(st2, 0, 6) == 2);    // same side

    return 0;
}
