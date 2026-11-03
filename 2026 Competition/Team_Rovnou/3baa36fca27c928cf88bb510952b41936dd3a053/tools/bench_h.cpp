// bench_h: L1 heuristic-quality bench (metric-design workflow, layer L1).
//
// Goal: a metric computable in SECONDS that predicts full-system
// superiority of heuristic choices WITHOUT a full simulation.
//
// What it does: loads one MovingAI .map, samples K (start, dir, goal)
// triples (goals drawn from a pool of <=64 unique goals so ground-truth
// tables stay seconds-fast), computes the ground-truth (pos,dir) BFS
// distance (unit move + unit rotation), then evaluates the heuristic
// ladder on:
//   - mean / p90 relative value error vs truth,
//   - successor-ordering agreement (the PIBT-relevant metric): % of
//     cell-neighbor candidate pairs ordered the same as truth, where a
//     candidate's truth score is rot(dir,di) + 1 + truth(ni, di),
//   - ns/query (hot-loop, pure lookup path), build us/goal-table,
//   - budget-aware effective score: agreement achievable within
//     X us/episode for X in {250, 1000, 5000}, with table builds
//     amortized at reuse in {1, 100} episodes/goal; an unaffordable mode
//     collapses to Manhattan agreement (the fallback chain's floor).
//
// Heuristic ladder:
//   manhattan   |dr| + |dc| (rotation-blind, free)
//   alt16       max over 16 landmarks |d(L,s) - d(L,g)| on cell graph
//               (uint16 tables; emulates the ALT fallback's 16-read query
//               cost model the iron forensics implicated)
//   cellbfs     per-goal exact cell BFS table (DistOracle::dist class)
//   posdir      per-goal exact (pos,dir) table (OrientH class) — equals
//               truth by construction; included so the bench prices it
//   posdir+lane same, with src/dp_fork/lane_field.h move weights (only
//               when that header is present; gauges the intended ordering
//               distortion lanes inject relative to unit-cost truth)
//
// Iron emulation (--no-iron-model to skip): the real iron map (~1.7M
// walkable) is not shipped in example_problems, so the bench prices it as
// a cost model: 16x 1.7M-entry uint16 landmark tables hit with random
// indices (cache-miss-dominated, the "16 random uint16 array reads per
// query" model) + per-goal build projections scaled from this map's
// measured ns/cell. This is the retro-check for "iron ALT 6.5x WORSE".
//
// Determinism: SplitMix64 with fixed seed, fixed tie-breaks, self-tested
// (sampling checksum recomputed, exact-mode invariants asserted).
//
// Usage: bench_h <map.map> [K=2000] [seed=12345] [--no-iron-model]

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "bench_common.h"

#if defined(__has_include)
#if __has_include("lane_field.h")
#include "lane_field.h"
#define BENCH_H_HAS_LANE_FIELD 1
#endif
#endif

using BenchCommon::Grid;
using BenchCommon::Hash;
using BenchCommon::Rng;

namespace {

constexpr int kGoalPool = 64;
constexpr int kLandmarks = 16;
constexpr int64_t kIronWalkable = 1700000;  // iron-class scale (model)
constexpr int kIronEpisodeQueries = 4000;   // model: Q = 4 x mean dist ~1000

enum Mode { kMan = 0, kAlt, kCell, kPosdir, kLane, kModeCount };
const char* kModeName[kModeCount] = {"manhattan", "alt16", "cellbfs",
                                     "posdir", "posdir+lane"};

struct ModeStats {
    bool present = false;
    double sum_rel_err = 0;
    std::vector<double> rel_errs;  // for p90
    int64_t pairs_agree = 0;
    int64_t pairs_total = 0;
    double ns_per_query = 0;
    double build_us_per_goal = 0;  // 0 = no per-goal build
    double agreement() const {
        return pairs_total > 0 ? double(pairs_agree) / double(pairs_total)
                               : 0.0;
    }
    double p90_err() {
        if (rel_errs.empty()) return 0;
        std::vector<double> v = rel_errs;
        const size_t idx = (v.size() * 9) / 10;
        std::nth_element(v.begin(), v.begin() + idx, v.end());
        return v[idx];
    }
};

struct Sample {
    int start, dir, goal_idx;  // goal_idx into the goal pool
};

int rot_cost(int from_dir, int to_dir) {
    const int d = (to_dir - from_dir) & 3;
    return d == 3 ? 1 : d;  // 0,1,2,1
}

int sgn(int64_t v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }

// Ground truth / posdir table: backward BFS over (walkable_idx*4 + dir)
// states from {(goal, d)} with unit move + unit rotation cost. With a
// lane weight table (cells*4 ints, nullptr = unit) it becomes a Dial
// Dijkstra (bucket queue, max edge cost is small). Mirrors
// src/dp_fork/orient_h.h build_into (reversed edges, deterministic).
void posdir_table(const Grid& g, const std::vector<int32_t>& widx,
                  const std::vector<int32_t>& wcell, int goal,
                  const std::vector<int>* lane_w, std::vector<int32_t>& out) {
    const int nstates = static_cast<int>(wcell.size()) * 4;
    out.assign(nstates, -1);
    if (widx[goal] < 0) return;
    int max_w = 1;
    if (lane_w != nullptr) {
        for (const int w : *lane_w) max_w = std::max(max_w, w);
    }
    const int nbuckets = max_w + 2;
    std::vector<std::vector<int32_t>> buckets(nbuckets);
    int32_t remaining = 0;
    const int goal_base = widx[goal] * 4;
    for (int d = 0; d < 4; ++d) {
        out[goal_base + d] = 0;
        buckets[0].push_back(goal_base + d);
        ++remaining;
    }
    auto relax = [&](int v, int32_t nd) {
        if (out[v] < 0 || nd < out[v]) {
            out[v] = nd;
            buckets[nd % nbuckets].push_back(v);
            ++remaining;
        }
    };
    std::vector<int32_t> settled(nstates, 0);
    for (int32_t dist = 0; remaining > 0; ++dist) {
        std::vector<int32_t>& b = buckets[dist % nbuckets];
        for (size_t i = 0; i < b.size(); ++i) {
            const int node = b[i];
            --remaining;
            if (settled[node] || out[node] != dist) continue;
            settled[node] = 1;
            const int cell = wcell[node >> 2];
            const int dir = node & 3;
            // Reverse of forward move (prev, dir) -> (cell, dir).
            int prev;
            if (BenchCommon::step_ok(g, cell, (dir + 2) & 3, prev)) {
                const int w =
                    lane_w == nullptr ? 1 : (*lane_w)[prev * 4 + dir];
                relax(widx[prev] * 4 + dir, dist + w);
            }
            // Rotations are symmetric, cost 1: CR then CCR.
            relax((node & ~3) | ((dir + 1) & 3), dist + 1);
            relax((node & ~3) | ((dir + 3) & 3), dist + 1);
        }
        b.clear();
    }
}

void fail(const char* msg) {
    std::fprintf(stderr, "SELF-TEST FAILED: %s\n", msg);
    std::exit(1);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr,
                     "usage: bench_h <map.map> [K] [seed] [--no-iron-model]\n");
        return 2;
    }
    const std::string map_path = argv[1];
    int K = 2000;
    uint64_t seed = 12345;
    bool iron_model = true;
    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--no-iron-model") == 0) iron_model = false;
        else if (i == 2) K = std::atoi(argv[i]);
        else if (i == 3) seed = std::strtoull(argv[i], nullptr, 10);
    }

    Grid g;
    if (!BenchCommon::load_map(map_path, g)) {
        std::fprintf(stderr, "cannot load map %s\n", map_path.c_str());
        return 2;
    }
    BenchCommon::label_components(g);
    std::printf("== bench_h L1 == map=%s %dx%d walkable=%d largest_comp=%d K=%d seed=%llu\n",
                map_path.c_str(), g.rows, g.cols, g.walkable, g.largest_size,
                K, static_cast<unsigned long long>(seed));

    // Walkable remap + cells of the largest component (sampling domain).
    std::vector<int32_t> widx(g.cells(), -1), wcell;
    std::vector<int32_t> comp_cells;
    for (int c = 0; c < g.cells(); ++c) {
        if (g.walk[c]) {
            widx[c] = static_cast<int32_t>(wcell.size());
            wcell.push_back(c);
            if (g.comp[c] == g.largest_comp) comp_cells.push_back(c);
        }
    }

    // --- Sampling (deterministic; checksum self-test re-runs it). ---
    auto draw_samples = [&](std::vector<int32_t>* goals_out,
                            std::vector<Sample>* samples_out) -> uint64_t {
        Rng rng(seed);
        Hash hash;
        const int npool = std::min<int>(kGoalPool, comp_cells.size());
        goals_out->clear();
        for (int i = 0; i < npool; ++i) {
            goals_out->push_back(
                comp_cells[rng.below(static_cast<uint32_t>(comp_cells.size()))]);
            hash.add(goals_out->back());
        }
        samples_out->clear();
        for (int i = 0; i < K; ++i) {
            Sample s;
            s.goal_idx = static_cast<int>(rng.below(npool));
            do {
                s.start = comp_cells[rng.below(
                    static_cast<uint32_t>(comp_cells.size()))];
            } while (s.start == (*goals_out)[s.goal_idx]);
            s.dir = static_cast<int>(rng.below(4));
            samples_out->push_back(s);
            hash.add(s.start);
            hash.add(s.dir);
            hash.add(s.goal_idx);
        }
        return hash.h;
    };
    std::vector<int32_t> goals;
    std::vector<Sample> samples;
    const uint64_t checksum1 = draw_samples(&goals, &samples);
    {
        std::vector<int32_t> goals2;
        std::vector<Sample> samples2;
        if (draw_samples(&goals2, &samples2) != checksum1)
            fail("sampling not deterministic");
    }
    const int npool = static_cast<int>(goals.size());

    // --- Lane weights (optional arm). ---
    std::vector<int> lane_w;
    bool lane_present = false;
#ifdef BENCH_H_HAS_LANE_FIELD
    {
        std::vector<int> map_vec(g.cells(), 1);
        for (int c = 0; c < g.cells(); ++c) map_vec[c] = g.walk[c] ? 0 : 1;
        DPFork::LaneField& lf = DPFork::LaneField::instance();
        lf.build(g.rows, g.cols, map_vec, map_path.c_str(), /*log=*/false);
        if (!lf.stats().connectivity_ok) fail("lane field connectivity");
        lane_w.assign(static_cast<size_t>(g.cells()) * 4, 1);
        for (int c = 0; c < g.cells(); ++c) {
            if (!g.walk[c]) continue;
            for (int d = 0; d < 4; ++d) lane_w[c * 4 + d] = lf.weight(c, d);
        }
        lane_present = true;
    }
#endif

    // --- Per-goal tables: truth (= posdir), cellbfs, posdir+lane. ---
    std::vector<std::vector<int32_t>> truth_tab(npool), cell_tab(npool),
        lane_tab(npool);
    double cell_build_us = 0, posdir_build_us = 0, lane_build_us = 0;
    for (int gi = 0; gi < npool; ++gi) {
        double t0 = BenchCommon::now_us();
        BenchCommon::cell_bfs(g, goals[gi], cell_tab[gi]);
        cell_build_us += BenchCommon::now_us() - t0;
        t0 = BenchCommon::now_us();
        posdir_table(g, widx, wcell, goals[gi], nullptr, truth_tab[gi]);
        posdir_build_us += BenchCommon::now_us() - t0;
        if (lane_present) {
            t0 = BenchCommon::now_us();
            posdir_table(g, widx, wcell, goals[gi], &lane_w, lane_tab[gi]);
            lane_build_us += BenchCommon::now_us() - t0;
        }
    }
    cell_build_us /= npool;
    posdir_build_us /= npool;
    if (lane_present) lane_build_us /= npool;

    // --- ALT-16: farthest-point landmarks on the largest component. ---
    std::vector<std::vector<uint16_t>> alt_tab;
    double alt_build_us_total = 0;
    {
        const double t0 = BenchCommon::now_us();
        std::vector<int32_t> dist;
        int lm = comp_cells[0];
        std::vector<int64_t> min_dist(g.cells(), INT64_MAX);
        for (int li = 0; li < kLandmarks; ++li) {
            BenchCommon::cell_bfs(g, lm, dist);
            std::vector<uint16_t> tab(g.cells(), 0xFFFF);
            for (int c = 0; c < g.cells(); ++c) {
                if (dist[c] >= 0)
                    tab[c] = static_cast<uint16_t>(
                        std::min<int32_t>(dist[c], 0xFFFE));
            }
            alt_tab.push_back(std::move(tab));
            int best = -1;
            int64_t best_d = -1;
            for (const int c : comp_cells) {
                if (dist[c] >= 0 && dist[c] < min_dist[c])
                    min_dist[c] = dist[c];
                if (min_dist[c] != INT64_MAX && min_dist[c] > best_d) {
                    best_d = min_dist[c];
                    best = c;
                }
            }
            lm = best >= 0 ? best : comp_cells[0];
        }
        alt_build_us_total = BenchCommon::now_us() - t0;
    }

    // --- Heuristic evaluators (cold path, used for error/ordering). ---
    auto h_man = [&](int a, int b) {
        const int ra = a / g.cols, ca = a % g.cols;
        const int rb = b / g.cols, cb = b % g.cols;
        return std::abs(ra - rb) + std::abs(ca - cb);
    };
    auto h_alt = [&](int a, int b) {
        int best = 0;
        for (int li = 0; li < kLandmarks; ++li) {
            const int da = alt_tab[li][a], db = alt_tab[li][b];
            if (da == 0xFFFF || db == 0xFFFF) continue;
            const int v = std::abs(da - db);
            if (v > best) best = v;
        }
        return best;
    };

    // --- Value error + successor-ordering agreement. ---
    ModeStats st[kModeCount];
    for (int m = 0; m < kModeCount; ++m)
        st[m].present = (m != kLane) || lane_present;
    double truth_sum = 0;
    for (const Sample& s : samples) {
        const std::vector<int32_t>& truth = truth_tab[s.goal_idx];
        const int32_t t_val = truth[widx[s.start] * 4 + s.dir];
        if (t_val < 0) fail("truth unreachable inside largest component");
        truth_sum += t_val;
        const int goal = goals[s.goal_idx];
        const double denom = std::max<int32_t>(1, t_val);
        int64_t hv[kModeCount];
        hv[kMan] = h_man(s.start, goal);
        hv[kAlt] = h_alt(s.start, goal);
        hv[kCell] = cell_tab[s.goal_idx][s.start];
        hv[kPosdir] = t_val;
        hv[kLane] = lane_present
                        ? lane_tab[s.goal_idx][widx[s.start] * 4 + s.dir]
                        : 0;
        // Invariants: alt <= cell <= truth <= lane (weights >= 1).
        if (hv[kAlt] > hv[kCell]) fail("ALT exceeds cell BFS distance");
        if (hv[kCell] > t_val) fail("cell BFS exceeds (pos,dir) truth");
        if (lane_present && hv[kLane] < t_val)
            fail("lane-weighted table below unit truth");
        for (int m = 0; m < kModeCount; ++m) {
            if (!st[m].present) continue;
            const double rel = std::abs(double(hv[m]) - t_val) / denom;
            st[m].sum_rel_err += rel;
            st[m].rel_errs.push_back(rel);
        }
        // Successor candidates: walkable cell-neighbors ni via heading di.
        int cand_cell[4], cand_dir[4], ncand = 0;
        for (int di = 0; di < 4; ++di) {
            int ni;
            if (BenchCommon::step_ok(g, s.start, di, ni) &&
                g.comp[ni] == g.largest_comp) {
                cand_cell[ncand] = ni;
                cand_dir[ncand] = di;
                ++ncand;
            }
        }
        int64_t t_sc[4], m_sc[kModeCount][4];
        for (int i = 0; i < ncand; ++i) {
            const int ni = cand_cell[i], di = cand_dir[i];
            const int rc = rot_cost(s.dir, di);
            t_sc[i] = rc + 1 + truth[widx[ni] * 4 + di];
            m_sc[kMan][i] = h_man(ni, goal);
            m_sc[kAlt][i] = h_alt(ni, goal);
            m_sc[kCell][i] = cell_tab[s.goal_idx][ni];
            m_sc[kPosdir][i] = rc + 1 + truth[widx[ni] * 4 + di];
            if (lane_present)
                m_sc[kLane][i] = rc + 1 + lane_tab[s.goal_idx][widx[ni] * 4 + di];
        }
        for (int i = 0; i < ncand; ++i) {
            for (int j = i + 1; j < ncand; ++j) {
                const int ts = sgn(t_sc[i] - t_sc[j]);
                for (int m = 0; m < kModeCount; ++m) {
                    if (!st[m].present) continue;
                    ++st[m].pairs_total;
                    if (sgn(m_sc[m][i] - m_sc[m][j]) == ts)
                        ++st[m].pairs_agree;
                }
            }
        }
    }
    const double mean_truth = truth_sum / K;

    // --- ns/query hot loops (pure lookup path, table pre-resolved per
    // sample as in OrientH::table_lookup usage). ---
    const int reps = std::max(1, 2000000 / K);
    volatile int64_t sink = 0;
    auto time_mode = [&](int m) -> double {
        const double t0 = BenchCommon::now_us();
        int64_t acc = 0;
        for (int r = 0; r < reps; ++r) {
            for (const Sample& s : samples) {
                switch (m) {
                    case kMan: acc += h_man(s.start, goals[s.goal_idx]); break;
                    case kAlt: acc += h_alt(s.start, goals[s.goal_idx]); break;
                    case kCell: acc += cell_tab[s.goal_idx][s.start]; break;
                    case kPosdir:
                        acc += truth_tab[s.goal_idx][widx[s.start] * 4 + s.dir];
                        break;
                    case kLane:
                        acc += lane_tab[s.goal_idx][widx[s.start] * 4 + s.dir];
                        break;
                }
            }
        }
        sink += acc;
        return (BenchCommon::now_us() - t0) * 1000.0 /
               (double(reps) * K);  // ns/query
    };
    for (int m = 0; m < kModeCount; ++m) {
        if (st[m].present) st[m].ns_per_query = time_mode(m);
    }
    st[kCell].build_us_per_goal = cell_build_us;
    st[kPosdir].build_us_per_goal = posdir_build_us;
    st[kLane].build_us_per_goal = lane_build_us;

    // --- Report. ---
    std::printf("mean_truth_dist=%.1f goal_pool=%d alt16_build_total_us=%.0f (one-time/map)\n",
                mean_truth, npool, alt_build_us_total);
    std::printf("%-12s %9s %9s %10s %11s %14s\n", "mode", "meanRelE",
                "p90RelE", "ordAgree", "ns/query", "build_us/goal");
    for (int m = 0; m < kModeCount; ++m) {
        if (!st[m].present) continue;
        std::printf("%-12s %9.4f %9.4f %9.1f%% %11.1f %14.1f\n", kModeName[m],
                    st[m].sum_rel_err / K, st[m].p90_err(),
                    100.0 * st[m].agreement(), st[m].ns_per_query,
                    st[m].build_us_per_goal);
    }

    // --- Budget-aware effective score. ---
    const int Q = std::max(16, static_cast<int>(4.0 * mean_truth));
    const double man_agree = st[kMan].agreement();
    std::printf("budget-aware (Q=%d h-queries/episode, fallback=manhattan %.1f%%)\n",
                Q, 100.0 * man_agree);
    std::printf("%-12s", "mode");
    const int budgets[3] = {250, 1000, 5000};
    for (const int X : budgets)
        std::printf("  X=%4dus r=1  X=%4dus r=100", X, X);
    std::printf("\n");
    for (int m = 0; m < kModeCount; ++m) {
        if (!st[m].present) continue;
        std::printf("%-12s", kModeName[m]);
        for (const int X : budgets) {
            for (const int reuse : {1, 100}) {
                const double ep_us = st[m].build_us_per_goal / reuse +
                                     Q * st[m].ns_per_query / 1000.0;
                const bool ok = ep_us <= X;
                std::printf("  %5.1f%%(%s)%*s",
                            100.0 * (ok ? st[m].agreement() : man_agree),
                            ok ? "ok" : "XX", 2, "");
            }
        }
        std::printf("\n");
    }

    // --- Iron-scale cost model (the "ALT 6.5x WORSE" retro-check). ---
    if (iron_model) {
        Rng rng(seed ^ 0xDEADBEEF);
        std::vector<std::vector<uint16_t>> iron_tabs(kLandmarks);
        for (auto& t : iron_tabs) {
            t.resize(kIronWalkable);
            for (auto& v : t) v = static_cast<uint16_t>(rng.next());
        }
        const int nq = 1000000;
        std::vector<uint32_t> qa(nq), qb(nq);
        for (int i = 0; i < nq; ++i) {
            qa[i] = rng.below(kIronWalkable);
            qb[i] = rng.below(kIronWalkable);
        }
        const double t0 = BenchCommon::now_us();
        int64_t acc = 0;
        for (int i = 0; i < nq; ++i) {
            int best = 0;
            for (int li = 0; li < kLandmarks; ++li) {
                const int v = std::abs(int(iron_tabs[li][qa[i]]) -
                                       int(iron_tabs[li][qb[i]]));
                if (v > best) best = v;
            }
            acc += best;
        }
        sink += acc;
        const double iron_alt_ns =
            (BenchCommon::now_us() - t0) * 1000.0 / nq;
        const double cell_ns_per_cell =
            cell_build_us * 1000.0 / std::max(1, g.walkable);
        const double posdir_ns_per_cell =
            posdir_build_us * 1000.0 / std::max(1, g.walkable);
        const double iron_cell_build_us =
            cell_ns_per_cell * kIronWalkable / 1000.0;
        const double iron_posdir_build_us =
            posdir_ns_per_cell * kIronWalkable / 1000.0;
        const double iron_alt_ep_us = kIronEpisodeQueries * iron_alt_ns / 1000.0;
        std::printf("iron-model (walkable=%lld, Q=%d): alt16=%.1f ns/q -> %.0f us/episode;"
                    " cellbfs build=%.0f us/goal (r=1) %.0f us (r=100);"
                    " posdir build=%.0f us/goal\n",
                    static_cast<long long>(kIronWalkable), kIronEpisodeQueries,
                    iron_alt_ns, iron_alt_ep_us, iron_cell_build_us,
                    iron_cell_build_us / 100.0, iron_posdir_build_us);
        std::printf("iron-model verdict: alt16 episode cost %s 250us budget;"
                    " exact tables %s at r=1 -> effective h collapses toward"
                    " manhattan while still PAYING query/build cost\n",
                    iron_alt_ep_us > 250 ? "BLOWS" : "fits",
                    iron_cell_build_us > 5000 ? "unaffordable" : "affordable");
    }

    // --- Self-tests. ---
    if (st[kPosdir].sum_rel_err != 0) fail("posdir mode must equal truth");
    if (st[kPosdir].pairs_agree != st[kPosdir].pairs_total)
        fail("posdir ordering must equal truth ordering");
    for (int gi = 0; gi < npool; ++gi) {
        for (int d = 0; d < 4; ++d) {
            if (truth_tab[gi][widx[goals[gi]] * 4 + d] != 0)
                fail("truth at goal state must be 0");
        }
    }
    std::printf("checksum=%llx SELF-TESTS: OK\n",
                static_cast<unsigned long long>(checksum1 ^ (sink & 0)));
    return 0;
}
