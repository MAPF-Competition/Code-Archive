#pragma once
// ============================================================================
// LOCAL PHI (LORR_PHI, default OFF) — SM2(b) Guided-PIBT local guidance layer.
//
// docs/SMALLMAP_PLAN.md §5: the GATE-SM1 ablation confirmed the lacam (loc,ori)
// generator pays a structural tax (a rotation occupies a joint-plan step and
// blocks others; W=61% vs incumbent 13.5%). SM2 is therefore re-based onto the
// incumbent CELL-SPACE causalPIBT (src/dp_fork/pibt.cpp). The LLLG "windowed
// search" layer moves to the rewrite track; what survives here is Guided-PIBT:
// a per-agent local reference path (Phi) + a STEP-INDEXED soft constraint table
// (SoftCT) whose congestion penalty chi is added to the successor ranking, in
// the same gp_h step-cost unit as Congestion::cong_w / OrientH / penalty_at.
//
// Distinction from the refuted LTM/global-heat-map (project_ltm_pivot): SoftCT
// is PER-AGENT, TIME-INDEXED (per step slot), and rebuilt every episode — it is
// never a static map field. That is exactly the R4 kill-criterion distinction:
// the win path is rotation/deadhead reduction via time-phased de-confliction,
// not a global density smear. If m=2 does not move rot%/deadhead in the [PHI]
// fields, the arm is killed.
//
// Knob discipline (three-state gate, the LaneField/Congestion precedent):
//   LORR_PHI        on/1 forces ON, off/0 forces OFF, unset -> map default (0).
//   LORR_PHI_KEY    first (default) | tie — where chi enters the successor sort.
//   LORR_PHI_W      alpha, the chi weight (default 20 = LLLG w_Phi).
//   LORR_PHI_M      refine passes m (default 2 = LLLG default).
//   LORR_PHI_H      reference-path horizon H (default 16).
//   LORR_PHI_FROZEN frozen agents become static SoftCT obstacles (default OFF).
//
// OFF path (enabled()==false): pibt.cpp guards every hook with `if (enabled())`,
// so the ranking is byte-identical to the incumbent (R4/R6). Determinism (R5):
// pure integer logic over vectors — no RNG, no wall clock in any decision.
//
// Header-only, framework-free: build_episode() is templated and duck-typed on
// the env (needs `cols` and `map` with 0 = free) so tests/local_phi_test.cpp
// compiles standalone (the congestion.h / lane_field.h pattern).
// ============================================================================

#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <utility>
#include <vector>

namespace DPFork {
namespace LocalPhi {

// --- knob gates -------------------------------------------------------------

// Per-map default (MapConfig), applied at init before the [Knobs] banner.
// 0 = off (ships 0 everywhere until a measured A/B flips a map).
inline int& map_default() {
    static int v = 0;
    return v;
}

// LORR_PHI three-state env override: unset -> 0, on/1 -> +1, off/0 -> -1.
inline int env_override() {
    static const int v = [] {
        const char* p = std::getenv("LORR_PHI");
        if (p == nullptr) return 0;
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
        return 0;
    }();
    return v;
}

// THE single gate: env override wins, else the per-map default.
inline bool enabled() {
    const int o = env_override();
    return o != 0 ? (o > 0) : map_default() > 0;
}

enum class KeyMode { First, Tie };

// LORR_PHI_KEY env override: -1 unset, 0 first, 1 tie (read once).
inline int key_env_override() {
    static const int v = [] {
        const char* p = std::getenv("LORR_PHI_KEY");
        if (p == nullptr || *p == '\0') return -1;
        if (std::strcmp(p, "tie") == 0) return 1;
        if (std::strcmp(p, "first") == 0) return 0;
        return -1;
    }();
    return v;
}

// Which sort key chi enters. Env wins. When unset, a MAP-PINNED phi
// (map_default()>0, e.g. rand via map_config) defaults to TIE — the safe,
// bounded arm; first-key is the measured -14% harmful arm and stays env-opt-in
// only, so no map pin can silently ship it.
inline KeyMode key_mode() {
    const int o = key_env_override();
    if (o == 1) return KeyMode::Tie;
    if (o == 0) return KeyMode::First;
    return map_default() > 0 ? KeyMode::Tie : KeyMode::First;
}

// Small cached positive-int env knob with a default (the LORR_CONG_W idiom).
inline int env_int(const char* name, int dflt) {
    const char* p = std::getenv(name);
    if (p == nullptr || *p == '\0') return dflt;
    char* end = nullptr;
    const long v = std::strtol(p, &end, 10);
    if (end != p && *end == '\0' && v >= 0) return static_cast<int>(v);
    return dflt;
}

inline int alpha() {
    static const int v = env_int("LORR_PHI_W", 20);
    return v;
}
inline int m_iters() {
    static const int v = env_int("LORR_PHI_M", 2);
    return v;
}
inline int horizon() {
    static const int v = env_int("LORR_PHI_H", 16);
    return v;
}
inline bool frozen_ct() {
    static const int v = [] {
        const char* p = std::getenv("LORR_PHI_FROZEN");
        if (p == nullptr) return 0;
        return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
    }();
    return v != 0;
}

struct BuildParams {
    int alpha = 20;
    int m = 2;
    int horizon = 16;
    bool frozen_ct = false;
};

// --- SoftCT: step-indexed reservation table ---------------------------------
//
// A dense (cell x step) reservation counter with O(1) epoch reset (the
// epibt_core.h / Congestion::Counter stamp pattern, lifted to 2D). add/remove
// are exact inverses (reversibility is T1); out-of-range slots are inert.
class SoftCT {
 public:
    static constexpr std::int16_t kMaxCount = 0x7FFF;

    void begin(int num_cells, int H) {
        if (num_cells < 0) num_cells = 0;
        if (H < 0) H = 0;
        const std::size_t need =
            static_cast<std::size_t>(num_cells) * static_cast<std::size_t>(H);
        if (num_cells != cells_ || H != horizon_) {
            count_.assign(need, 0);
            stamp_.assign(need, 0);
            epoch_ = 0;
            cells_ = num_cells;
            horizon_ = H;
        }
        ++epoch_;
    }

    void add(int cell, int step) {
        const long i = idx(cell, step);
        if (i < 0) return;
        touch(i);
        if (count_[i] < kMaxCount) ++count_[i];
    }

    void remove(int cell, int step) {
        const long i = idx(cell, step);
        if (i < 0) return;
        if (stamp_[i] == epoch_ && count_[i] > 0) --count_[i];
    }

    int level(int cell, int step) const {
        const long i = idx(cell, step);
        if (i < 0) return 0;
        return stamp_[i] == epoch_ ? count_[i] : 0;
    }

    int num_cells() const { return cells_; }
    int horizon() const { return horizon_; }

 private:
    long idx(int cell, int step) const {
        if (cell < 0 || cell >= cells_ || step < 0 || step >= horizon_)
            return -1;
        return static_cast<long>(cell) * horizon_ + step;
    }
    void touch(long i) {
        if (stamp_[i] != epoch_) {
            stamp_[i] = epoch_;
            count_[i] = 0;
        }
    }

    std::vector<std::int16_t> count_;
    std::vector<std::uint32_t> stamp_;
    int cells_ = 0;
    int horizon_ = 0;
    std::uint32_t epoch_ = 0;
};

// --- [PHI] diagnostic fields ------------------------------------------------
struct Fields {
    long built = 0;    // agents whose reference path was built (pass 0)
    long refined = 0;  // per-agent refine rebuilds across all m passes
    long chi_hits = 0; // chi queries that returned a positive penalty
    long off_path = 0; // selections that left the agent's reference next-cell
};

// --- episode state singleton ------------------------------------------------
struct State {
    SoftCT ct;
    std::vector<std::vector<int>> paths;  // per-agent reference path (step-idx)
    std::vector<int> realized;            // per-agent realized progress index
    int alpha = 0;                        // chi weight from the last build
    Fields fields;
};

inline State& state() {
    static State s;
    return s;
}

inline SoftCT& soft_ct() { return state().ct; }
inline const Fields& fields() { return state().fields; }
inline void reset_fields() { state().fields = Fields{}; }

// Wipe all episode state (models the OFF path: chi inert, no reference path).
inline void clear() {
    State& s = state();
    s.paths.clear();
    s.realized.clear();
    s.alpha = 0;
    s.ct.begin(0, 0);
}

// The agent's realized progress index (shift-by-realized origin).
inline int reference_step(int agent) {
    State& s = state();
    if (agent < 0 || agent >= static_cast<int>(s.realized.size())) return 0;
    return s.realized[agent];
}

// The cell the agent's reference path says it should enter next (or -1).
inline int reference_next(int agent) {
    State& s = state();
    if (agent < 0 || agent >= static_cast<int>(s.paths.size())) return -1;
    const int step = reference_step(agent) + 1;
    const std::vector<int>& p = s.paths[agent];
    if (step < 0 || step >= static_cast<int>(p.size())) return -1;
    return p[step];
}

// chi at an EXPLICIT step slot, excluding the agent's own reservation on that
// slot (self-subtraction: an agent must not penalise its own reserved cell).
inline int chi_at(int agent, int cell, int step, int alpha_w) {
    State& s = state();
    int lvl = s.ct.level(cell, step);
    if (agent >= 0 && agent < static_cast<int>(s.paths.size()) && step >= 0 &&
        step < static_cast<int>(s.paths[agent].size()) &&
        s.paths[agent][step] == cell) {
        --lvl;
    }
    if (lvl < 0) lvl = 0;
    const int c = alpha_w * lvl;
    if (c > 0) ++s.fields.chi_hits;
    return c;
}

// chi for a PIBT successor cell: the congestion the agent's NEXT move (slot
// realized+1) would meet, scaled by the build's alpha. Time indexing is what
// separates this from a static field: each agent reads its own progress slot.
inline int chi(int agent, int cell) {
    State& s = state();
    if (agent < 0 || agent >= static_cast<int>(s.realized.size())) return 0;
    return chi_at(agent, cell, s.realized[agent] + 1, s.alpha);
}

// Note a chosen successor for [PHI] off_path accounting (pibt.cpp calls this
// after committing agent's move).
inline void note_selection(int agent, int chosen_cell) {
    const int nxt = reference_next(agent);
    if (nxt >= 0 && chosen_cell != nxt) ++state().fields.off_path;
}

// --- successor ranking seam -------------------------------------------------
struct RankKey {
    int primary;  // the value pibt.cpp adds to min_heuristic
    int tie_phi;  // the value pibt.cpp folds into the tie-break layer
};

// First: chi enters the PRIMARY key (can flip the best successor, LLLG form).
// Tie:   primary is untouched (best-h invariant preserved); chi only tie-breaks.
inline RankKey rank_key(int base_h, int chi_val, KeyMode mode) {
    if (mode == KeyMode::First) return RankKey{base_h + chi_val, 0};
    return RankKey{base_h, chi_val};
}

// --- reference-path construction --------------------------------------------

template <class Env>
inline bool cell_free(const Env* env, int cell) {
    if (env == nullptr) return false;
    if (cell < 0 || cell >= static_cast<int>(env->map.size())) return false;
    return env->map[cell] == 0;
}

template <class Env>
inline int neighbors_of(const Env* env, int cell, int out[4]) {
    int n = 0;
    const int cols = env->cols;
    const int size = static_cast<int>(env->map.size());
    const int col = cols > 0 ? cell % cols : 0;
    if (col + 1 < cols && cell_free(env, cell + 1)) out[n++] = cell + 1;
    if (col > 0 && cell_free(env, cell - 1)) out[n++] = cell - 1;
    if (cell + cols < size && cell_free(env, cell + cols)) out[n++] = cell + cols;
    if (cell - cols >= 0 && cell_free(env, cell - cols)) out[n++] = cell - cols;
    return n;
}

// Greedy congestion-aware reference path: at each step pick the successor (or
// wait) minimising h + alpha*SoftCT.level(cell, step). Deterministic tie-break
// on lowest cell id (R5). Own reservations are removed by the caller first, so
// `ct` reflects only OTHER agents.
template <class Env, class Hf>
inline std::vector<int> build_path(const Env* env, int start, int goal, Hf h,
                                   SoftCT& ct, int alpha, int H) {
    std::vector<int> path;
    path.reserve(static_cast<std::size_t>(H));
    path.push_back(start);
    int cur = start;
    for (int s = 1; s < H; ++s) {
        if (cur == goal) {
            path.push_back(goal);
            continue;
        }
        int best = cur;
        long best_cost =
            static_cast<long>(h(cur)) + static_cast<long>(alpha) * ct.level(cur, s);
        int nb[4];
        const int n = neighbors_of(env, cur, nb);
        for (int k = 0; k < n; ++k) {
            const int v = nb[k];
            const long cost = static_cast<long>(h(v)) +
                              static_cast<long>(alpha) * ct.level(v, s);
            if (cost < best_cost || (cost == best_cost && v < best)) {
                best = v;
                best_cost = cost;
            }
        }
        path.push_back(best);
        cur = best;
    }
    return path;
}

inline void reserve(SoftCT& ct, const std::vector<int>& p) {
    for (int s = 0; s < static_cast<int>(p.size()); ++s) ct.add(p[s], s);
}
inline void unreserve(SoftCT& ct, const std::vector<int>& p) {
    for (int s = 0; s < static_cast<int>(p.size()); ++s) ct.remove(p[s], s);
}

template <class Hf>
inline long path_cost(const std::vector<int>& p, Hf h, const SoftCT& ct,
                      int alpha) {
    long c = 0;
    for (int s = 0; s < static_cast<int>(p.size()); ++s)
        c += static_cast<long>(h(p[s])) +
             static_cast<long>(alpha) * ct.level(p[s], s);
    return c;
}

// Build per-agent reference paths and populate SoftCT. `heuristic(agent, cell)`
// is the guide distance (production passes a lambda over get_gp_h; the lanes /
// flow assets it already bakes in are inherited into the cost). Pass 0 builds
// each agent in order (later agents avoid earlier ones); each refine pass then
// rebuilds every agent against the FULL current reservation and keeps whichever
// of {new greedy path, old path} has the lower cost — so the per-agent
// objective, hence the temporal overlap, is non-increasing in m (T4).
template <class Env, class H>
inline void build_episode(const Env* env, const std::vector<int>& starts,
                          const std::vector<int>& goals, H heuristic,
                          const std::vector<int>& realized,
                          const BuildParams& p) {
    State& st = state();
    const int N = static_cast<int>(starts.size());
    const int cells = env != nullptr ? static_cast<int>(env->map.size()) : 0;
    st.ct.begin(cells, p.horizon);
    st.paths.assign(static_cast<std::size_t>(N), {});
    st.realized.assign(static_cast<std::size_t>(N), 0);
    for (int i = 0; i < N; ++i)
        st.realized[i] = i < static_cast<int>(realized.size()) ? realized[i] : 0;
    st.alpha = p.alpha;
    st.fields.built = 0;
    st.fields.refined = 0;

    for (int i = 0; i < N; ++i) {
        auto hi = [&](int c) { return heuristic(i, c); };
        std::vector<int> path =
            build_path(env, starts[i], goals[i], hi, st.ct, p.alpha, p.horizon);
        reserve(st.ct, path);
        st.paths[i] = std::move(path);
        ++st.fields.built;
    }

    for (int pass = 1; pass <= p.m; ++pass) {
        for (int i = 0; i < N; ++i) {
            auto hi = [&](int c) { return heuristic(i, c); };
            unreserve(st.ct, st.paths[i]);
            std::vector<int> np = build_path(env, starts[i], goals[i], hi, st.ct,
                                             p.alpha, p.horizon);
            const long cnew = path_cost(np, hi, st.ct, p.alpha);
            const long cold = path_cost(st.paths[i], hi, st.ct, p.alpha);
            if (cnew <= cold) {
                reserve(st.ct, np);
                st.paths[i] = std::move(np);
            } else {
                reserve(st.ct, st.paths[i]);
            }
            ++st.fields.refined;
        }
    }
}

}  // namespace LocalPhi
}  // namespace DPFork
