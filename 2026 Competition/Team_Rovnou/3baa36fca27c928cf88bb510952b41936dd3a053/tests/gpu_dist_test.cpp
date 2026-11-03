// gpu_dist_test: correctness + determinism + gating tests for the GPU
// multi-source BFS distance backbone (src/dp_fork/gpu_dist.h).
//
// WHAT THIS TEST CAN PROVE (no GPU on the build/dev machine):
//   1. The CPU TWIN's source-BATCHED multi-source BFS produces fields that
//      are BIT-IDENTICAL to a plain, independent per-source BFS reference
//      (the same algorithm SYSU's level-sync kernel computes — see gpu_dist.h
//      header for the equivalence argument). This is the correctness anchor
//      AND, since the CPU twin is also the runtime fallback, it tests the
//      thing that ALWAYS runs when no GPU is present.
//   2. Determinism: re-running the batched build yields identical bytes.
//   3. Gating logic: available() is FALSE on a non-CUDA build (the local
//      reality); enabled() honours LORR_GPU_DIST (opt-in, default OFF) and is
//      independent of available(); build_distance_fields() dispatches to the
//      CPU twin whenever the GPU path is not (available && enabled).
//
// WHAT THIS TEST CANNOT PROVE (documented honestly): that the CUDA kernel in
// gpu_dist.cu produces GPU==CPU bytes. That assertion requires a real device
// and is only exercised on the eval box (see gpu_dist.h submission plan).
//
// Compiles with plain g++ (no nvcc, no CUDA headers): the .cu is never
// referenced; only the always-compiled CPU twin in the header is tested.

#include "../src/dp_fork/gpu_dist.h"

#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <vector>

using DPFork::GpuDist::kUnreach;

namespace {

// Independent reference: plain single-source BFS over a row-major walkable
// map into a flat uint16 field of size rows*cols. Walls => kUnreach. This
// shares NO code with the batched twin under test, so an agreement assert is
// a real cross-check, not a tautology.
std::vector<uint16_t> ref_bfs(int rows, int cols,
                              const std::vector<uint8_t>& walk, int src) {
    const int cells = rows * cols;
    std::vector<uint16_t> out(cells, kUnreach);
    if (src < 0 || src >= cells || !walk[src]) return out;
    std::deque<int> q;
    out[src] = 0;
    q.push_back(src);
    const int moves[4] = {1, -1, cols, -cols};
    while (!q.empty()) {
        const int cur = q.front();
        q.pop_front();
        const uint16_t dc = out[cur];
        const int col = cur % cols;
        for (int m = 0; m < 4; ++m) {
            if (m == 0 && col == cols - 1) continue;  // east edge
            if (m == 1 && col == 0) continue;         // west edge
            const int nxt = cur + moves[m];
            if (nxt < 0 || nxt >= cells || !walk[nxt]) continue;
            if (out[nxt] != kUnreach) continue;
            out[nxt] = static_cast<uint16_t>(dc + 1);
            q.push_back(nxt);
        }
    }
    return out;
}

// Hand-built 7x7 map. '.' walkable, '#' wall. A vertical wall column with a
// single gap forces detours (BFS != Manhattan), plus a fully-enclosed cell to
// exercise the unreachable (kUnreach) path.
//   row0: . . . # . . .
//   row1: . . . # . . .
//   row2: . . . # . . .
//   row3: . . . . . . .   <- gap at (3,3) is the only crossing
//   row4: . . . # . . .
//   row5: . . . # # # #
//   row6: . . . # . . X   <- (6,6) fully walled in (X = isolated walkable)
const char* kMap7x7[7] = {
    "...#...",
    "...#...",
    "...#...",
    ".......",
    "...#...",
    "...####",
    "...#..X",
};

void build_walk(std::vector<uint8_t>& walk, int& rows, int& cols) {
    rows = 7;
    cols = 7;
    walk.assign(rows * cols, 0);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
            walk[r * cols + c] = (kMap7x7[r][c] != '#') ? 1 : 0;
}

int cell(int r, int c) { return r * 7 + c; }

}  // namespace

int main() {
    int rows = 0, cols = 0;
    std::vector<uint8_t> walk;
    build_walk(walk, rows, cols);

    // Sources: corners, the gap cell, an interior cell, and the isolated cell.
    const std::vector<int> sources = {
        cell(0, 0), cell(0, 6), cell(6, 0),
        cell(3, 3), cell(2, 2), cell(6, 6),
    };

    // ---- Test 1: batched twin == per-source reference (correctness) --------
    std::vector<std::vector<uint16_t>> fields;
    DPFork::GpuDist::build_distance_fields(rows, cols, walk, sources, fields);
    assert(fields.size() == sources.size());
    for (size_t s = 0; s < sources.size(); ++s) {
        const std::vector<uint16_t> ref = ref_bfs(rows, cols, walk, sources[s]);
        assert(fields[s].size() == ref.size());
        for (size_t i = 0; i < ref.size(); ++i) {
            if (fields[s][i] != ref[i]) {
                std::cerr << "MISMATCH src=" << sources[s] << " cell=" << i
                          << " twin=" << fields[s][i] << " ref=" << ref[i]
                          << std::endl;
                return 1;
            }
        }
    }
    std::cout << "  test1 batched==per-source BFS: OK" << std::endl;

    // ---- Test 2: detour sanity (BFS distance reflects the single gap) ------
    // (0,4) is right of the wall; from (0,0) the only path goes down to the
    // gap at row 3, across, and back up: |0-3|+|0-3| + |3-3|+|3-4| + |3-0| =
    // Manhattan 4 is impossible through the wall. Confirm it exceeds Manhattan.
    {
        const int src = cell(0, 0), dst = cell(0, 4);
        const int man = 4;  // |0-0| + |0-4|
        const uint16_t d = fields[0][dst];
        assert(d != kUnreach);
        assert(d > man);  // forced detour around the wall column
    }
    // Isolated cell (6,6) is unreachable from every other source, and a BFS
    // rooted AT it reaches only itself.
    {
        // From (0,0): (6,6) unreachable.
        assert(fields[0][cell(6, 6)] == kUnreach);
        // Field rooted at (6,6) (sources[5]): distance 0 to self, kUnreach
        // to a known-open far cell.
        assert(fields[5][cell(6, 6)] == 0);
        assert(fields[5][cell(0, 0)] == kUnreach);
    }
    std::cout << "  test2 detour + unreachable sanity: OK" << std::endl;

    // ---- Test 3: determinism (bit-identical re-run) ------------------------
    std::vector<std::vector<uint16_t>> fields2;
    DPFork::GpuDist::build_distance_fields(rows, cols, walk, sources, fields2);
    assert(fields2 == fields);  // vector<vector<uint16_t>> deep equality
    std::cout << "  test3 determinism (bit-identical): OK" << std::endl;

    // ---- Test 4: gating logic ----------------------------------------------
    // available(): TRUE only if LORR_CUDA was built AND a working GPU is
    // detected. This binary is compiled WITHOUT -DLORR_CUDA, so it MUST be
    // false regardless of any env or hardware.
#ifdef LORR_CUDA
    // If someone builds the test under CUDA, available() may be either value
    // depending on hardware; we only assert it is a clean bool and does not
    // crash. The GPU==CPU byte assertion belongs on the eval box.
    (void)DPFork::GpuDist::available();
#else
    assert(DPFork::GpuDist::available() == false);
#endif

    // enabled(): honours LORR_GPU_DIST (opt-in, default OFF), independent of
    // available(). We can only test the gate logic here; setenv before the
    // first cached read.
    {
        // Default (unset) => OFF.
        unsetenv("LORR_GPU_DIST");
        assert(DPFork::GpuDist::enabled_uncached(nullptr) == false);
        assert(DPFork::GpuDist::enabled_uncached("off") == false);
        assert(DPFork::GpuDist::enabled_uncached("0") == false);
        assert(DPFork::GpuDist::enabled_uncached("on") == true);
        assert(DPFork::GpuDist::enabled_uncached("1") == true);
    }

    // gpu_path_active() == available() && enabled(). Without CUDA, available()
    // is false, so the GPU path is NEVER active and the dispatch ALWAYS uses
    // the CPU twin (the bytes asserted bit-identical above).
#ifndef LORR_CUDA
    setenv("LORR_GPU_DIST", "on", 1);  // even with the gate ON...
    assert(DPFork::GpuDist::gpu_path_active() == false);  // ...no GPU => CPU.
    unsetenv("LORR_GPU_DIST");
#endif
    std::cout << "  test4 gating (available/enabled/dispatch): OK" << std::endl;

    std::cout << "gpu_dist_test: all tests passed" << std::endl;
    return 0;
}
