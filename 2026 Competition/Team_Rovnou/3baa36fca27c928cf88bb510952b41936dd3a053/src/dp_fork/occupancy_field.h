#pragma once
// ============================================================================
// src/dp_fork/occupancy_field.h -- STATIC per-cell OCCUPANCY penalty.
//
// The FW guide-path A* (search.cpp) carries an all_vertex_flow term: cells that
// many agents pass through are penalised, so routes spread off hot cells. With
// frank_wolfe BANNED, flow[] is all-zero and that term vanishes; the directed
// lane fields we DO have (lane_field.h geometric, offline_guidance.h data-driven)
// only penalise going the WRONG WAY -- they do NOT penalise a HIGH-TRAFFIC cell
// regardless of direction. Measured: directional strength is not the lever
// (LANES_PENALTY 10->511, 100->484). The warehouse conf=0 gridlock is agents
// piling collision-free into the SAME hot cells; the missing term is occupancy.
//
// make_occupancy_field estimates per-cell traffic OFFLINE (random shortest-path
// sampling, one Frank-Wolfe-free pass) and returns a per-cell penalty that grows
// with traffic^2 (the winners' Sum-usage^2 emphasis: NMS all_vertex_flow / SYSU).
// Computed ONCE per map, frozen, FW-INDEPENDENT. Injected into the guide-path A*
// cost so the cost-to-go routes AROUND predicted-busy cells. Gate: LORR_OCC.
// ============================================================================
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

#include "lacam_grid.h"

namespace DPFork {
namespace Lacam {

// Per-(cell,direction) directed usage from `samples` random shortest paths
// (BFS, deterministic given seed). Shared sampler -- offline_guidance.h's
// directional field is the SAME estimate read per-axis; occupancy reads the
// per-cell magnitude. Factored here so the two never diverge.
inline std::vector<long long> sample_edge_usage(const Grid& g, int samples,
                                                std::uint32_t seed) {
    const int C = g.cells();
    std::vector<long long> usage(static_cast<std::size_t>(C) * 4, 0);
    if (samples < 1) return usage;
    std::vector<int> freecells;
    freecells.reserve(static_cast<std::size_t>(C));
    for (int c = 0; c < C; ++c)
        if (g.is_free(c)) freecells.push_back(c);
    if (freecells.size() < 2) return usage;

    std::vector<int> par(static_cast<std::size_t>(C), -1);
    std::vector<int> dirto(static_cast<std::size_t>(C), -1);
    std::vector<int> gen(static_cast<std::size_t>(C), -1);  // BFS visit stamp
    std::vector<int> q;
    q.reserve(static_cast<std::size_t>(C));
    std::mt19937 rng(seed);
    std::uniform_int_distribution<int> pick(
        0, static_cast<int>(freecells.size()) - 1);

    for (int s = 0; s < samples; ++s) {
        const int src = freecells[pick(rng)];
        const int dst = freecells[pick(rng)];
        if (src == dst) continue;
        q.clear();
        q.push_back(src);
        gen[src] = s;
        par[src] = -1;
        bool found = false;
        for (std::size_t qi = 0; qi < q.size() && !found; ++qi) {
            const int c = q[qi];
            for (int d = 0; d < 4; ++d) {
                const int nc = g.forward_cell(c, d);
                if (nc < 0 || gen[nc] == s) continue;
                gen[nc] = s;
                par[nc] = c;
                dirto[nc] = d;
                if (nc == dst) { found = true; break; }
                q.push_back(nc);
            }
        }
        if (!found) continue;
        for (int c = dst; par[c] >= 0; c = par[c])
            ++usage[static_cast<std::size_t>(par[c]) * 4 + dirto[c]];
    }
    return usage;
}

// Per-cell occupancy penalty in A*-cost units: 0 for idle cells, up to ~`scale`
// for the busiest. occ[c] = round(scale * (use[c]/max_use)^2) -- the squared
// ratio is the Sum-usage^2 emphasis (busiest stand out; moderate traffic barely
// penalised, so admissibility damage stays bounded). Deterministic.
inline std::vector<int> make_occupancy_field(const Grid& g, int samples = 4000,
                                             int scale = 8,
                                             std::uint32_t seed = 0x9e3779b9u) {
    const int C = g.cells();
    std::vector<int> occ(static_cast<std::size_t>(C), 0);
    if (scale < 1 || C <= 0) return occ;

    const std::vector<long long> usage = sample_edge_usage(g, samples, seed);
    std::vector<long long> use(static_cast<std::size_t>(C), 0);
    long long mx = 0;
    for (int c = 0; c < C; ++c) {
        long long u = 0;
        for (int d = 0; d < 4; ++d)
            u += usage[static_cast<std::size_t>(c) * 4 + d];
        use[static_cast<std::size_t>(c)] = u;
        if (u > mx) mx = u;
    }
    if (mx <= 0) return occ;

    for (int c = 0; c < C; ++c) {
        const long long u = use[static_cast<std::size_t>(c)];
        if (u <= 0) continue;
        const double r = static_cast<double>(u) / static_cast<double>(mx);
        occ[static_cast<std::size_t>(c)] =
            static_cast<int>(static_cast<double>(scale) * r * r + 0.5);
    }
    return occ;
}

}  // namespace Lacam

// Process-global occupancy field, mirroring LaneField (kept in namespace DPFork
// like LaneField, so search.cpp / planner.cpp reference it unqualified): built
// once per map at planner init, then read-only (thread-safe under the parallel
// LNS). Gate LORR_OCC (opt-in, default OFF). Injected into the guide-path A*.
class OccupancyField {
public:
    static OccupancyField& instance() {
        static OccupancyField f;
        return f;
    }

    // Strict on/1 gate (default OFF), same convention as every other knob.
    static bool enabled() {
        const char* p = std::getenv("LORR_OCC");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }
    // LORR_OCC_SCALE: max per-cell penalty in A*-cost units (default 8,
    // clamp [1,255]). LORR_OCC_SAMPLES: shortest-path samples (default 4000).
    static int scale_cfg() {
        const char* p = std::getenv("LORR_OCC_SCALE");
        if (p == nullptr) return 8;
        int x = std::atoi(p);
        return x < 1 ? 1 : (x > 255 ? 255 : x);
    }
    static int samples_cfg() {
        const char* p = std::getenv("LORR_OCC_SAMPLES");
        if (p == nullptr) return 4000;
        int x = std::atoi(p);
        return x < 1 ? 1 : x;
    }

    // LORR_OCC_TIE (opt-in, default OFF): occupancy-AWARE TIE-BREAK. Unlike
    // LORR_OCC (which adds occupancy to the guide-A* COST -> forces detours ->
    // measured -2.9%..-5% on room), this feeds occupancy ONLY into the
    // tie_breaker, so among EQUAL-cost guide paths the search prefers the
    // LESS-busy cell (door) -- spreading flow at ZERO detour cost. This is the
    // right lever class for room: its measured win came from the deterministic
    // tie-break (+7.3%, replacing rand()%2); this orders that same tie-break by
    // occupancy instead of by an arbitrary per-cell hash.
    //
    // ⚠️ MEASURED REFUTED 2026-06-27 (room A/B 6 seeds, --local): LORR_OCC_TIE
    // = -3.74% (W=0.08) / -3.84% (W=0.099), DEFAULT OFF. The static field causes
    // HERDING: every agent prefers the SAME low-occupancy doors -> they pile
    // there -> re-concentration, the opposite of spread. The arbitrary
    // det_cell_jitter (+7.3%) is actually the BETTER tie-break because its
    // per-cell pseudo-random ordering DECORRELATES agents (natural spread); occ-
    // ordering overrides that decorrelation. Effect is monotonic-negative in the
    // weight (W->0 returns to baseline), so no positive regime exists. Confirms:
    // STATIC guidance cannot solve room's local congestion -- to cost it forces
    // detours (OCC -5%), to the tie-break it herds (OCC_TIE -3.7%); the lever is
    // already maxed by the deterministic decorrelated tie-break. Documented
    // dead-end, kept env-gated OFF (default path byte-identical).
    static bool tie_enabled() {
        const char* p = std::getenv("LORR_OCC_TIE");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }
    // The field must be built if EITHER consumer (cost or tie-break) is on.
    static bool should_build() { return enabled() || tie_enabled(); }
    // LORR_OCC_TIE_W: tie-break weight (default 0.08, clamped to [0, 0.099] so
    // it stays UNDER the 0.1 forward-preference gap -> occupancy spreads WITHIN
    // a turn-state and never adds a turn; it is a pure tie-break, not a cost).
    static double tie_weight_cfg() {
        const char* p = std::getenv("LORR_OCC_TIE_W");
        if (p == nullptr) return 0.08;
        double x = std::atof(p);
        return x < 0.0 ? 0.0 : (x > 0.099 ? 0.099 : x);
    }
    // Pure: occupancy contribution to a cell's tie_breaker, in [0, weight].
    // occ_penalty = penalty(cell) in [0, scale]; lower occupancy -> lower value
    // -> preferred by cmp_less_of. Pure + branch-clamped so it is unit-testable.
    static double tie_value(int occ_penalty, int scale, double weight) {
        if (scale <= 0 || weight <= 0.0) return 0.0;
        double norm = static_cast<double>(occ_penalty) / static_cast<double>(scale);
        if (norm > 1.0) norm = 1.0;
        if (norm < 0.0) norm = 0.0;
        return weight * norm;
    }

    // Build once from the map (zero cost while gated off). Duck-typed Env:
    // reads env->rows, env->cols, env->map (0 = walkable).
    template <class Env>
    void init(const Env* env) {
        if (!should_build() || env == nullptr) return;
        build(env->rows, env->cols, env->map, /*log=*/true);
    }

    void build(int rows, int cols, const std::vector<int>& map,
               bool log = true) {
        const int n = rows * cols;
        occ_.clear();
        if (n <= 0 || static_cast<int>(map.size()) < n) return;
        const auto t0 = std::chrono::steady_clock::now();
        Lacam::Grid g(rows, cols);
        for (int i = 0; i < n; ++i)
            if (map[i] != 0) g.set_wall(i);
        const int scale = scale_cfg();
        const int samples = samples_cfg();
        occ_ = Lacam::make_occupancy_field(g, samples, scale);
        if (log) {
            long long hot = 0;
            int mx = 0;
            for (int v : occ_) {
                if (v > 0) ++hot;
                if (v > mx) mx = v;
            }
            const long long ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - t0)
                    .count();
            std::fprintf(stderr,
                         "[OccField] cells=%d hot=%lld max=%d scale=%d "
                         "samples=%d build_ms=%lld\n",
                         n, hot, mx, scale, samples, ms);
        }
    }

    int penalty(int cell) const {
        if (occ_.empty() || cell < 0 ||
            static_cast<std::size_t>(cell) >= occ_.size())
            return 0;
        return occ_[static_cast<std::size_t>(cell)];
    }
    bool built() const { return !occ_.empty(); }

private:
    std::vector<int> occ_;
};

}  // namespace DPFork
