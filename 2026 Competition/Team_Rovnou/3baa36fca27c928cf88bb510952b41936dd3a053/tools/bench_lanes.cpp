// bench_lanes: L2 guidance/lane-field exposure bench (metric-design
// workflow, layer L2).
//
// Goal: a seconds-fast, no-simulation metric for guidance fields that
// retro-explains the measured plug forensics (orz cavern plugs) and the
// crisscross regime sensitivity, by measuring how much OPPOSING flow a
// lane policy leaves inside narrow passages (head-on "wedge" potential)
// and what detour cost it charges for that.
//
// Method: load one MovingAI .map; sample K OD pairs (origins uniform on
// the largest component, destinations from a pool of <=64 so one backward
// Dijkstra per destination serves many origins); route lane-respecting
// shortest paths (exact steepest-descent walk on the per-destination
// distance field, deterministic tie-break = smallest direction index);
// accumulate per-directed-edge flow; report per policy:
//   - mean detour vs the unrestricted (unweighted BFS) shortest path,
//   - opposing-flow volume: sum over undirected edges of
//     min(flow_forward, flow_backward) — total and restricted to NARROW
//     segments (passage cross-section width <= 2), normalized per 1000
//     traversed steps (the wedge potential),
//   - on orz900d: opposing + traversal load inside the 5 known plug
//     complexes (bboxes from the plug forensics).
//
// Policies compared:
//   no-lanes      all edge weights 1 (baseline)
//   crisscross    +8 against-flow on row/col parity preferred directions
//                 (exact convention of src/dp_fork/guidance.h:
//                 even row -> E, odd row -> W; even col -> S, odd col -> N)
//   split-x-sec   src/dp_fork/lane_field.h weights (1 vs 10): one-way
//                 1-wide corridors by corridor ordinal parity + split
//                 cross-sections for width 2..8 passages
//
// Determinism: SplitMix64 fixed seed, exact-descent assertion on every
// step, no-lanes arm must reproduce BFS distances exactly (self-test).
//
// Usage: bench_lanes <map.map> [K=2000] [seed=12345]

#include <algorithm>
#include <cstdio>

#include "bench_common.h"
#include "lane_field.h"

using BenchCommon::Grid;
using BenchCommon::Hash;
using BenchCommon::Rng;

namespace {

constexpr int kDestPool = 64;
constexpr int kNarrowWidth = 2;
constexpr int kCrissPenalty = 8;  // guidance.h default LORR_GUIDE_P

enum Policy { kNone = 0, kCriss, kSplit, kPolicyCount };
const char* kPolicyName[kPolicyCount] = {"no-lanes", "crisscross",
                                         "split-x-sec"};

// orz900d plug complexes from the plug forensics: (rmin,rmax,cmin,cmax).
struct BBox { int rmin, rmax, cmin, cmax; };
const BBox kOrzPlugs[5] = {{480, 500, 1090, 1110},
                           {560, 575, 975, 995},
                           {416, 436, 1010, 1045},
                           {416, 445, 590, 615},
                           {304, 316, 1024, 1040}};

struct PolicyResult {
    double mean_detour = 0;
    int64_t total_steps = 0;
    int64_t opp_total = 0;
    int64_t opp_narrow = 0;
    std::vector<uint32_t> flow;  // cells*4 directed-edge traversals
    double opp_per_k() const {
        return total_steps > 0 ? 1000.0 * opp_total / total_steps : 0;
    }
    double narrow_per_k() const {
        return total_steps > 0 ? 1000.0 * opp_narrow / total_steps : 0;
    }
};

void fail(const char* msg) {
    std::fprintf(stderr, "SELF-TEST FAILED: %s\n", msg);
    std::exit(1);
}

// Backward Dial-Dijkstra: dist[u] = min cost u -> dest under w(from,dir).
void backward_dijkstra(const Grid& g, int dest,
                       const std::vector<uint8_t>& w,
                       std::vector<int32_t>& dist) {
    dist.assign(g.cells(), -1);
    int max_w = 1;
    for (const uint8_t v : w) max_w = std::max<int>(max_w, v);
    const int nbuckets = max_w + 2;
    std::vector<std::vector<int32_t>> buckets(nbuckets);
    std::vector<uint8_t> settled(g.cells(), 0);
    dist[dest] = 0;
    buckets[0].push_back(dest);
    int64_t remaining = 1;
    for (int32_t d = 0; remaining > 0; ++d) {
        std::vector<int32_t>& b = buckets[d % nbuckets];
        for (size_t i = 0; i < b.size(); ++i) {
            const int u = b[i];
            --remaining;
            if (settled[u] || dist[u] != d) continue;
            settled[u] = 1;
            // Incoming edges p -> u via dir dd: p is u's neighbor in the
            // opposite direction (grid moves are symmetric in validity).
            for (int dd = 0; dd < 4; ++dd) {
                int p;
                if (!BenchCommon::step_ok(g, u, (dd + 2) & 3, p)) continue;
                const int32_t nd = d + w[p * 4 + dd];
                if (dist[p] < 0 || nd < dist[p]) {
                    dist[p] = nd;
                    buckets[nd % nbuckets].push_back(p);
                    ++remaining;
                }
            }
        }
        b.clear();
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: bench_lanes <map.map> [K] [seed]\n");
        return 2;
    }
    const std::string map_path = argv[1];
    const int K = argc > 2 ? std::atoi(argv[2]) : 2000;
    const uint64_t seed = argc > 3 ? std::strtoull(argv[3], nullptr, 10) : 12345;

    Grid g;
    if (!BenchCommon::load_map(map_path, g)) {
        std::fprintf(stderr, "cannot load map %s\n", map_path.c_str());
        return 2;
    }
    BenchCommon::label_components(g);
    std::printf("== bench_lanes L2 == map=%s %dx%d walkable=%d largest_comp=%d K=%d seed=%llu\n",
                map_path.c_str(), g.rows, g.cols, g.walkable, g.largest_size,
                K, static_cast<unsigned long long>(seed));

    std::vector<int32_t> comp_cells;
    for (int c = 0; c < g.cells(); ++c) {
        if (g.walk[c] && g.comp[c] == g.largest_comp) comp_cells.push_back(c);
    }

    // Passage cross-section width per cell = min(horizontal run, vertical
    // run) — the lane_field.h cross-section criterion.
    std::vector<int32_t> width(g.cells(), 0);
    {
        std::vector<int32_t> hlen(g.cells(), 0), vlen(g.cells(), 0);
        for (int r = 0; r < g.rows; ++r) {
            int c = 0;
            while (c < g.cols) {
                if (!g.walk[r * g.cols + c]) { ++c; continue; }
                int e = c;
                while (e < g.cols && g.walk[r * g.cols + e]) ++e;
                for (int k = c; k < e; ++k) hlen[r * g.cols + k] = e - c;
                c = e;
            }
        }
        for (int c = 0; c < g.cols; ++c) {
            int r = 0;
            while (r < g.rows) {
                if (!g.walk[r * g.cols + c]) { ++r; continue; }
                int e = r;
                while (e < g.rows && g.walk[e * g.cols + c]) ++e;
                for (int k = r; k < e; ++k) vlen[k * g.cols + c] = e - r;
                r = e;
            }
        }
        for (int c = 0; c < g.cells(); ++c) {
            if (g.walk[c]) width[c] = std::min(hlen[c], vlen[c]);
        }
    }

    // --- Policy weight fields (cells*4, uint8). ---
    std::vector<std::vector<uint8_t>> wfield(kPolicyCount);
    for (int p = 0; p < kPolicyCount; ++p)
        wfield[p].assign(static_cast<size_t>(g.cells()) * 4, 1);
    for (int c = 0; c < g.cells(); ++c) {  // crisscross (guidance.h rules)
        const int row = c / g.cols, col = c % g.cols;
        uint8_t* wc = &wfield[kCriss][static_cast<size_t>(c) * 4];
        if (row & 1) wc[0] = 1 + kCrissPenalty; else wc[2] = 1 + kCrissPenalty;
        if (col & 1) wc[1] = 1 + kCrissPenalty; else wc[3] = 1 + kCrissPenalty;
    }
    {
        std::vector<int> map_vec(g.cells(), 1);
        for (int c = 0; c < g.cells(); ++c) map_vec[c] = g.walk[c] ? 0 : 1;
        DPFork::LaneField& lf = DPFork::LaneField::instance();
        lf.build(g.rows, g.cols, map_vec, map_path.c_str(), /*log=*/false);
        if (!lf.stats().connectivity_ok) fail("lane field connectivity");
        for (int c = 0; c < g.cells(); ++c) {
            if (!g.walk[c]) continue;
            for (int d = 0; d < 4; ++d)
                wfield[kSplit][static_cast<size_t>(c) * 4 + d] =
                    static_cast<uint8_t>(lf.weight(c, d));
        }
        std::printf("split-x-sec field: biased=%d coverage=%.1f%% h1=%d v1=%d wide=%d\n",
                    lf.stats().biased,
                    100.0 * lf.stats().biased /
                        std::max(1, lf.stats().walkable),
                    lf.stats().h1, lf.stats().v1, lf.stats().wide);
    }

    // --- Deterministic OD sampling (dest pool + origins). ---
    Rng rng(seed);
    Hash hash;
    const int npool = std::min<int>(kDestPool, comp_cells.size());
    std::vector<int32_t> dests(npool);
    for (int i = 0; i < npool; ++i) {
        dests[i] = comp_cells[rng.below(static_cast<uint32_t>(comp_cells.size()))];
        hash.add(dests[i]);
    }
    std::vector<int32_t> origins(K), od_dest(K);
    for (int i = 0; i < K; ++i) {
        od_dest[i] = static_cast<int>(rng.below(npool));
        do {
            origins[i] = comp_cells[rng.below(
                static_cast<uint32_t>(comp_cells.size()))];
        } while (origins[i] == dests[od_dest[i]]);
        hash.add(origins[i]);
        hash.add(od_dest[i]);
    }

    // Unrestricted BFS distances per destination (shared baseline).
    std::vector<std::vector<int32_t>> bfs(npool);
    for (int di = 0; di < npool; ++di) BenchCommon::cell_bfs(g, dests[di], bfs[di]);

    // --- Route + accumulate per policy. ---
    PolicyResult res[kPolicyCount];
    for (int p = 0; p < kPolicyCount; ++p) {
        res[p].flow.assign(static_cast<size_t>(g.cells()) * 4, 0);
        std::vector<std::vector<int32_t>> dist(npool);
        for (int di = 0; di < npool; ++di)
            backward_dijkstra(g, dests[di], wfield[p], dist[di]);
        double detour_sum = 0;
        for (int i = 0; i < K; ++i) {
            const std::vector<int32_t>& dd = dist[od_dest[i]];
            const int dest = dests[od_dest[i]];
            int u = origins[i];
            int64_t steps = 0;
            while (u != dest) {
                int best_dir = -1, best_to = -1;
                int32_t best_cost = INT32_MAX;
                for (int d = 0; d < 4; ++d) {
                    int v;
                    if (!BenchCommon::step_ok(g, u, d, v) || dd[v] < 0)
                        continue;
                    const int32_t c = wfield[p][u * 4 + d] + dd[v];
                    if (c < best_cost) {
                        best_cost = c;
                        best_dir = d;
                        best_to = v;
                    }
                }
                if (best_dir < 0 || best_cost != dd[u])
                    fail("path descent not exact (Dijkstra/walk mismatch)");
                ++res[p].flow[u * 4 + best_dir];
                u = best_to;
                ++steps;
                if (steps > 4LL * g.cells()) fail("path walk did not terminate");
            }
            const int32_t base = bfs[od_dest[i]][origins[i]];
            if (base <= 0) fail("BFS baseline unreachable");
            if (p == kNone && steps != base)
                fail("no-lanes path must equal BFS distance");
            detour_sum += double(steps - base) / base;
            res[p].total_steps += steps;
        }
        res[p].mean_detour = detour_sum / K;
        // Opposing volume over undirected edges (E and S cover each once).
        for (int c = 0; c < g.cells(); ++c) {
            if (!g.walk[c]) continue;
            for (int d = 0; d < 2; ++d) {  // 0=E, 1=S
                int v;
                if (!BenchCommon::step_ok(g, c, d, v)) continue;
                const uint32_t f1 = res[p].flow[c * 4 + d];
                const uint32_t f2 = res[p].flow[v * 4 + (d + 2)];
                const uint32_t opp = std::min(f1, f2);
                res[p].opp_total += opp;
                if (std::min(width[c], width[v]) <= kNarrowWidth)
                    res[p].opp_narrow += opp;
            }
        }
        hash.add(res[p].total_steps);
        hash.add(res[p].opp_total);
    }

    // --- Report. ---
    std::printf("%-12s %9s %12s %10s %10s %11s %12s\n", "policy", "detour%",
                "steps", "oppTotal", "opp/1k", "oppNarrow", "narrow/1k");
    for (int p = 0; p < kPolicyCount; ++p) {
        std::printf("%-12s %8.2f%% %12lld %10lld %10.2f %11lld %12.2f\n",
                    kPolicyName[p], 100.0 * res[p].mean_detour,
                    static_cast<long long>(res[p].total_steps),
                    static_cast<long long>(res[p].opp_total),
                    res[p].opp_per_k(),
                    static_cast<long long>(res[p].opp_narrow),
                    res[p].narrow_per_k());
    }

    // --- orz plug-complex loads (only when the bboxes fit the map). ---
    const bool is_orz = g.rows == 656 && g.cols == 1491;
    if (is_orz) {
        std::printf("plug complexes (rmin-rmax,cmin-cmax): traversals / opposing\n");
        for (int bi = 0; bi < 5; ++bi) {
            const BBox& b = kOrzPlugs[bi];
            std::printf("  P%d(%d-%d,%d-%d):", bi + 1, b.rmin, b.rmax, b.cmin,
                        b.cmax);
            for (int p = 0; p < kPolicyCount; ++p) {
                int64_t trav = 0, opp = 0;
                for (int r = b.rmin; r <= b.rmax && r < g.rows; ++r) {
                    for (int c = b.cmin; c <= b.cmax && c < g.cols; ++c) {
                        const int u = r * g.cols + c;
                        if (!g.walk[u]) continue;
                        for (int d = 0; d < 2; ++d) {
                            int v;
                            if (!BenchCommon::step_ok(g, u, d, v)) continue;
                            const int vr = v / g.cols, vc = v % g.cols;
                            if (vr < b.rmin || vr > b.rmax || vc < b.cmin ||
                                vc > b.cmax)
                                continue;
                            const uint32_t f1 = res[p].flow[u * 4 + d];
                            const uint32_t f2 = res[p].flow[v * 4 + (d + 2)];
                            trav += f1 + f2;
                            opp += std::min(f1, f2);
                        }
                    }
                }
                std::printf(" %s=%lld/%lld", kPolicyName[p],
                            static_cast<long long>(trav),
                            static_cast<long long>(opp));
            }
            std::printf("\n");
        }
    }

    std::printf("checksum=%llx SELF-TESTS: OK\n",
                static_cast<unsigned long long>(hash.h));
    return 0;
}
