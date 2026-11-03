// Unit test for src/dp_fork/dist_oracle.h — the large-map distance layer
// that replaces the Manhattan fallback (flat uint16 per-goal BFS tables
// with LRU budget + ALT landmark lower bounds).
//
// Compiled by `make test-standalone` with -I inc -I default_planner and
// boost includes (SharedEnvironment dependency).
#include <cassert>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <thread>

#include "SharedEnv.h"
#include "../src/dp_fork/dist_oracle.h"

int main() {
    // 7x7 map with a wall splitting two columns except a gap at the bottom:
    // Manhattan badly underestimates around the wall.
    //   . . . # . . .
    //   . . . # . . .
    //   . . . # . . .
    //   . . . # . . .
    //   . . . # . . .
    //   . . . # . . .
    //   . . . . . . .   <- gap row
    SharedEnvironment env;
    env.rows = 7; env.cols = 7;
    env.map.assign(49, 0);
    for (int r = 0; r < 6; ++r) env.map[r * 7 + 3] = 1;

    DPFork::DistOracle::init(&env, /*landmarks=*/4, /*budget_mb=*/64);

    // Exact distances around the wall: (0,2)=cell 2 to (0,4)=cell 4.
    // Manhattan = 2; true path goes down to row 6, across, and back: 14.
    int d = DPFork::DistOracle::dist(&env, 2, 4);
    assert(d == 14);

    // Symmetric query (table rooted at the other goal).
    assert(DPFork::DistOracle::dist(&env, 4, 2) == 14);

    // Straight-line case stays exact.
    assert(DPFork::DistOracle::dist(&env, 0, 2) == 2);

    // Same cell.
    assert(DPFork::DistOracle::dist(&env, 10, 10) == 0);

    // ALT lower bound (no cached table): must be >= manhattan and <= exact.
    int alt = DPFork::DistOracle::alt_h(&env, 2, 4);
    assert(alt >= 2 && alt <= 14);

    // Speculative planner workers must not mutate the process-global ALTQ
    // counters. The suppression state is thread-local so the main planner's
    // diagnostics remain enabled while a candidate rollout is isolated.
    DPFork::DistOracle::reset_altq_episode();
    assert(DPFork::DistOracle::altq_recording_enabled());
    std::thread speculative_worker([&] {
        DPFork::DistOracle::ScopedAltQRecording suppress(false);
        assert(!DPFork::DistOracle::altq_recording_enabled());
        (void)DPFork::DistOracle::alt_h(&env, 2, 4);
    });
    speculative_worker.join();
    assert(DPFork::DistOracle::altq_recording_enabled());
    assert(DPFork::DistOracle::st().altq.queries == 0);
    (void)DPFork::DistOracle::alt_h(&env, 2, 4);
    assert(DPFork::DistOracle::st().altq.queries == 1);

    // Unreachable: wall cell queries fall back to Manhattan, never crash.
    int w = DPFork::DistOracle::dist(&env, 2, 3);  // 3 is a wall cell
    assert(w >= 1);

    // LRU eviction: tiny budget forces eviction without breaking results.
    DPFork::DistOracle::init(&env, 4, /*budget_mb=*/0);  // ~1-table budget floor
    assert(DPFork::DistOracle::dist(&env, 2, 4) == 14);
    assert(DPFork::DistOracle::dist(&env, 45, 4) >= 1);
    assert(DPFork::DistOracle::dist(&env, 2, 4) == 14);  // rebuilt after evict

    // Shipped all-pairs artifact path: write a valid artifact for this
    // 7x7 map into a temp dir, point file_storage_path at it, re-init,
    // and verify O(1) exact lookups (incl. the around-the-wall case).
    {
        DPFork::DistOracle::init(&env, 4, 64);  // rebuild state, no artifact
        auto& s = DPFork::DistOracle::st();
        const int W = s.walkable;
        std::string dir = "/tmp/lorr_oracle_test";
        std::string cmd = "mkdir -p " + dir;
        std::system(cmd.c_str());
        std::string path = dir + "/dist_ap_7x7_" + std::to_string(W) + ".bin";
        FILE* f = std::fopen(path.c_str(), "wb");
        const char magic[8] = {'L','O','R','R','D','S','T','1'};
        uint32_t hdr[4] = {7, 7, static_cast<uint32_t>(W), 1};
        std::fwrite(magic, 1, 8, f);
        std::fwrite(hdr, 4, 4, f);
        std::fwrite(s.wcell.data(), 4, W, f);
        std::vector<uint16_t> row;
        for (int g = 0; g < W; ++g) {
            DPFork::DistOracle::bfs_into(&env, s.wcell[g], row);
            std::fwrite(row.data(), 2, W, f);
        }
        std::fclose(f);

        env.file_storage_path = dir;
        DPFork::DistOracle::init(&env, 4, 64);
        assert(DPFork::DistOracle::st().ap != nullptr);
        assert(DPFork::DistOracle::ap_dist(2, 4) == 14);
        assert(DPFork::DistOracle::ap_dist(4, 2) == 14);
        assert(DPFork::DistOracle::ap_dist(0, 2) == 2);
        const uint16_t* r4 = DPFork::DistOracle::ap_row(4);
        assert(r4 != nullptr);
        assert(DPFork::DistOracle::row_lookup(r4, 2) == 14);
        assert(DPFork::DistOracle::dist(&env, 2, 4) == 14);  // ap-served
        // Wall cell behaves (falls back, no crash).
        assert(DPFork::DistOracle::ap_dist(2, 3) == -1);
        // Corrupt-size artifact is rejected.
        std::ofstream(path, std::ios::app) << "junk";
        DPFork::DistOracle::init(&env, 4, 64);
        assert(DPFork::DistOracle::st().ap == nullptr);
    }

    std::cout << "dist_oracle test passed" << std::endl;
    return 0;
}
