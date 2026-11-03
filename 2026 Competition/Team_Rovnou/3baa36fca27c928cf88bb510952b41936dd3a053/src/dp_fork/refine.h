#pragma once
// Flow-aware destroy-repair parallel refine (LORR_REFINE, R3 default OFF).
//
// The winner-class anytime neighborhood destroy-repair
// (project_winner_core_lns / project_winner_parallel_racing: "the prize =
// neighborhood destroy-repair"). Fills the same leftover episode budget as
// restart racing (restart_racing.h) but with a DIFFERENT operator: instead of K
// full re-rollouts, it takes the committed best-of-K plan and runs K
// independent workers that DESTROY a small agent x step neighborhood and REPAIR
// it against the fixed reservation of the untouched agents, scored by the same
// flow-aware get_gp_h objective (restart_racing.h block_score). The committed
// plan is replaced ONLY by a candidate that is BOTH feasible AND strictly
// better (pick_best) => the layer is provably no-worse-than-base. Committing a
// worse/infeasible plan is exactly the -42% LNS / invalid-action failure mode
// (project_winner_parallel_racing, the 2026-06-11 incident class); pick_best
// forecloses it structurally.
//
// WHY it exists (honest, per feedback_verify_logs_not_scores): the 2026-07-01
// material gate showed the flow-aware FULL-ROLLOUT refine (restart racing) does
// NOT convert score gains to throughput on random (K8==K1, sign-test p=1.0 =
// the objective-independent selection ceiling, project_selection_ceiling_unittest).
// The ONE untested cell is flow-aware DESTROY-REPAIR (a neighborhood operator,
// not a full re-rollout); this layer IS that blind bet. It is default-OFF and
// A/B-revertible against the shipped 5.688, so a null/negative production result
// costs zero score.
//
// R3: the eval box sets no env vars => enabled() is false => planner.cpp skips
// the refine block entirely => byte-identical to the incumbent. Determinism
// (R5) is inherited from Restarts::seed_for (reused, not reimplemented): every
// per-worker decision keys off (episode_index, worker_index), never a thread id.
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <unordered_map>
#include <vector>

namespace DPFork {
namespace Refine {

// Opt-in gate (R3). Single source of truth — the [Knobs] banner and
// planner.cpp dispatch on THIS function (R2: never a duplicated reimpl).
inline bool& map_default() {
    static bool d = false;
    return d;
}
inline bool enabled() {
    const char* p = std::getenv("LORR_REFINE");
    if (p != nullptr) {
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return true;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return false;
    }
    return map_default();
}

// Default destroy-repair worker count per episode. Raising K converts the
// leftover parallel budget into more neighborhood attempts (best-of-K
// diversity), the same headroom restart racing fills with re-rollouts.
constexpr int kMaxRefine = 8;

// Number of destroy-repair workers per episode (LORR_REFINE_K, default 8,
// clamped [1, 1024]). OFF/default (env unset) is byte-identical to the constant.
inline int refine_k() {
    static const int v = [] {
        const char* e = std::getenv("LORR_REFINE_K");
        int want = e != nullptr ? std::atoi(e) : 0;
        if (want <= 0) want = kMaxRefine;
        if (want < 1) want = 1;
        if (want > 1024) want = 1024;
        return want;
    }();
    return v;
}

// Parallelize the K destroy-repair workers across std::threads (LORR_REFINE_PAR,
// default OFF). OFF: sequential, same worker order. Determinism is preserved
// either way — per-(episode, worker) seeds via Restarts::seed_for, no thread id
// in any decision (R5). OFF is byte-identical to the sequential path (the
// eval box sets no env vars).
inline bool refine_par_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_REFINE_PAR");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Worker thread count: min(refine_k(), hardware_concurrency), overridable by
// LORR_REFINE_THREADS, clamped to [1, refine_k()]. hardware_concurrency() may
// return 0 (unknown) -> 1.
inline int refine_threads() {
    static const int v = [] {
        const int k = refine_k();
        const char* e = std::getenv("LORR_REFINE_THREADS");
        int want = e != nullptr ? std::atoi(e) : 0;
        if (want <= 0) {
            unsigned hw = std::thread::hardware_concurrency();
            want = hw == 0 ? 1 : static_cast<int>(hw);
        }
        if (want < 1) want = 1;
        if (want > k) want = k;
        return want;
    }();
    return v;
}

// Destroy neighborhood size: how many agents each worker re-solves (the rest
// keep their incumbent precedence). LORR_REFINE_NBR, default 8, clamped [1, 4096].
constexpr int kNeighborSize = 8;
inline int refine_neighbor_size() {
    static const int v = [] {
        const char* e = std::getenv("LORR_REFINE_NBR");
        int want = e != nullptr ? std::atoi(e) : 0;
        if (want <= 0) want = kNeighborSize;
        if (want < 1) want = 1;
        if (want > 4096) want = 4096;
        return want;
    }();
    return v;
}

// A scored destroy-repair candidate. The plan itself lives in planner.cpp's
// worker (a std::vector<std::vector<Action>> copy of the committed block); this
// POD is the reduce surface so the accept rule is pure and unit-testable.
struct RefineCandidate {
    long long score = 0;   // flow-aware block_score (get_gp_h units, R1)
    bool feasible = false; // survived the collision replay (vertex/edge/swap)
};

// NO-WORSE-THAN-BASE reduce (the safety contract): return the index of the
// feasible candidate with the highest score that STRICTLY beats base_score, or
// -1 to keep the incumbent. Lowest index breaks ties (deterministic). The
// committed plan can therefore only improve or stay — never regress, never go
// infeasible. This is what makes the whole layer safe to ship default-OFF and
// bounded on the downside if ever flipped.
inline int pick_best(long long base_score,
                     const std::vector<RefineCandidate>& cands) {
    int best = -1;
    long long best_score = base_score;
    for (std::size_t i = 0; i < cands.size(); ++i) {
        if (!cands[i].feasible) continue;
        if (cands[i].score > best_score) {
            best_score = cands[i].score;
            best = static_cast<int>(i);
        }
    }
    return best;
}

// Collision detector for a replayed multi-step candidate plan: cells[i][t] is
// the cell agent i occupies at step t (t=0 is the shared start configuration;
// every row has the same length). Returns true iff the plan is conflict-free:
// no VERTEX conflict (two agents on one cell at one step) and no EDGE/SWAP
// conflict (two agents exchange cells across one step). A cell of -1 marks an
// undefined/off-map slot and is ignored (a deadline-truncated worker leaves
// tail slots undefined). This is the feasibility gate that fills
// RefineCandidate.feasible: a destroy-repair candidate failing it is never
// committed (no-worse-than-base), so it is the structural guard against the
// 2026-06-11 invalid-action class -- the refine can never emit a colliding plan.
// (Following into a just-vacated cell is allowed, matching the discrete MAPF
// model; box-geometry is the executor's ActionModel concern, not the refine's.)
inline bool cells_conflict_free(const std::vector<std::vector<int>>& cells) {
    if (cells.empty()) return true;
    const std::size_t n = cells.size();
    const std::size_t steps = cells[0].size();
    for (std::size_t i = 1; i < n; ++i) {
        if (cells[i].size() != steps) return false;  // ragged = malformed plan
    }
    for (std::size_t t = 0; t < steps; ++t) {
        // Vertex: no two agents share a cell at step t.
        std::unordered_map<int, int> occ;  // cell -> first agent seen
        for (std::size_t i = 0; i < n; ++i) {
            const int c = cells[i][t];
            if (c < 0) continue;  // undefined slot
            if (!occ.emplace(c, static_cast<int>(i)).second) return false;
        }
        // Swap: no two agents exchange cells between step t and t+1.
        if (t + 1 < steps) {
            std::unordered_map<long long, int> moves;  // (from<<32|to) -> agent
            for (std::size_t i = 0; i < n; ++i) {
                const int u = cells[i][t];
                const int v = cells[i][t + 1];
                if (u < 0 || v < 0 || u == v) continue;  // stay/undefined
                const long long rev = (static_cast<long long>(v) << 32) |
                                      static_cast<unsigned>(u);
                if (moves.count(rev)) return false;  // another agent does v->u
                const long long fwd = (static_cast<long long>(u) << 32) |
                                      static_cast<unsigned>(v);
                moves.emplace(fwd, static_cast<int>(i));
            }
        }
    }
    return true;
}

// Neighborhood-focused priority jitter (the DESTROY-REPAIR operator, vs restart
// racing's full-fleet jitter): keep the incumbent priority `base[i]` for every
// agent, then RE-DRAW the tie-break fraction (keeping the integer priority
// class = the semantics) for ONLY a seeded neighborhood of `neighbor_size`
// agents -- the "destroyed" set. Feeding this to the PIBT rollout re-solves the
// neighborhood's precedence while the untouched agents keep their incumbent
// order (so they tend to reproduce their incumbent paths): a soft destroy-repair
// localized to a neighborhood, not a whole-fleet re-roll. Deterministic in
// `seed` (R5) via xorshift64; distinct fractions on a fine grid keep std::sort a
// strict order almost surely (PIBT resolves the measure-zero ties). This is what
// distinguishes the LORR_REFINE cell (flow-aware DESTROY-REPAIR) from the
// measured-null flow-aware FULL-ROLLOUT restart racing.
inline std::vector<double> neighborhood_jitter(const std::vector<double>& base,
                                               std::uint32_t seed,
                                               int neighbor_size) {
    std::vector<double> out = base;
    const int n = static_cast<int>(base.size());
    if (n == 0) return out;
    int k = neighbor_size < 1 ? 1 : (neighbor_size > n ? n : neighbor_size);
    std::uint64_t s = seed != 0 ? seed : 0x9E3779B97F4A7C15ull;
    auto next = [&s]() {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return s;
    };
    for (int j = 0; j < k; ++j) {
        const int a = static_cast<int>(next() % static_cast<std::uint64_t>(n));
        const double cls = std::floor(base[a]);
        const double frac =
            (static_cast<double>(next() % 100000ull) + 0.5) / 100001.0;
        out[a] = cls + frac;
    }
    return out;
}

}  // namespace Refine
}  // namespace DPFork
