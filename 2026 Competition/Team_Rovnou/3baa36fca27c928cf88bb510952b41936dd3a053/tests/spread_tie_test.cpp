// Unit test: WHY a per-agent-decorrelated tie-break can spread door load where a
// GLOBAL preference herds.
//
// Measured this session: LORR_OCC_TIE (a GLOBAL low-occupancy preference) HERDED
// -3.74% -- every agent preferred the SAME quiet door and piled there. The fix
// hypothesis: a PER-AGENT decorrelated tie-break sends different agents to
// different EQUAL-cost doors. This models the door-load consequence (throughput
// at a bank of 1-wide doors is bounded by the BUSIEST door, since each passes
// ~1 agent/tick), pinning: global pref -> max_load = N (1 door used); per-agent
// -> max_load ~ N/K (all K doors used). It does NOT claim the real A/B is
// positive (per-agent decorrelation also risks losing the +7.3% coherence) --
// it pins the UPSIDE the real measurement then accepts or refutes.
#include <cassert>
#include <cstdint>
#include <vector>

// splitmix-style hash (same family as search.cpp det_cell_jitter).
static uint64_t mix(uint64_t z) {
    z += 0x9e3779b97f4a7c15ULL;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31);
}

// Each agent picks ONE of K equal-cost doors; return the per-door load vector.
// global=true  -> every agent picks the same argmin (door 0): a herd.
// global=false -> agent i picks door mix(agent_seed=i) % K: per-agent spread.
static std::vector<int> door_load(int N, int K, bool global) {
    std::vector<int> load(K, 0);
    for (int i = 0; i < N; ++i) {
        int door = global ? 0 : static_cast<int>(mix((uint64_t)i) % (uint64_t)K);
        load[door]++;
    }
    return load;
}
static int max_load(const std::vector<int>& v) {
    int m = 0;
    for (int x : v) m = x > m ? x : m;
    return m;
}
static int doors_used(const std::vector<int>& v) {
    int u = 0;
    for (int x : v) u += (x > 0);
    return u;
}

int main() {
    const int N = 100, K = 8;

    // GLOBAL preference: all 100 agents to door 0 -> 1 door used, max_load 100.
    auto g = door_load(N, K, /*global=*/true);
    assert(doors_used(g) == 1);
    assert(max_load(g) == N);

    // PER-AGENT: spread across the K doors -> all used, max_load ~ N/K.
    auto p = door_load(N, K, /*global=*/false);
    assert(doors_used(p) == K);            // every door carries traffic
    assert(max_load(p) < max_load(g));     // strictly less concentrated
    assert(max_load(p) <= 2 * (N / K));    // within 2x of perfect balance N/K

    // Throughput at 1-wide doors ~ doors_used / max_load proxy: per-agent wins.
    // (K doors each ~N/K vs 1 door with N): the busiest-door bottleneck drops ~Kx.
    assert(max_load(g) >= K * (max_load(p) / 2));

    // Determinism: same seeds -> same assignment (no rand, reproducible like the
    // shipped det_cell_jitter -- the coherence the A/B must not lose too much of).
    auto p2 = door_load(N, K, false);
    assert(p == p2);

    // Degenerate: K=1 (a single 1-wide door, no alternative) -> cannot spread;
    // per-agent and global are identical. This is room's topological worst case:
    // when there is only ONE equal-cost door, NO tie-break can spread it.
    assert(door_load(N, 1, false) == door_load(N, 1, true));

    return 0;
}
