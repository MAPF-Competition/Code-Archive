#pragma once
// Restart racing over PIBT rollouts (LORR_RESTARTS, R3 default OFF).
//
// Fills the leftover episode budget the FW convergence cap (I4) freed up:
// measured 2026-06, most episodes leave the bulk of their PIBT share unused
// (incumbent uses ~20-80ms of it). With the gate on, planner.cpp re-runs
// the FULL multi-step PIBT rollout up to kMaxRestarts times with a permuted
// priority tie-break, scores every block, and emits the best one. With the
// gate off (production: the eval box sets no env vars) the planner path is
// byte-identical to today.
//
// SA mode (LORR_SA, composes with LORR_RESTARTS=on): same loop, same
// budget, same scoring — only the PROPOSAL and ACCEPTANCE rules change.
// Plain mode draws a FRESH independent tie-break permutation per restart
// (RRG-style). SA mode keeps the permutation behind the best block so far
// (seeded from the first rollout's identity permutation — the greedy seed
// the L4 bench found mandatory), perturbs it LOCALLY (sa_swap_count pair
// swaps), and runs Metropolis acceptance against a CURRENT baseline with a
// geometrically cooled temperature in score units (R1). Best-so-far is
// retained separately and is what gets emitted: the block can never be
// worse than plain restart racing's first rollout. L4 evidence
// (tools/bench_l4.cpp): SA beats greedy-once and random-restart greedy on
// the open/dense and hd-delay snapshot classes; corridor classes show no
// benefit (per-map defaults live in map_config.h sa_anneal).
//
// Permutation mechanism (documented per the design brief):
//   Incumbent priorities are "integer class + fractional tie-break".
//   The INTEGER part carries the semantics — +1 aging per episode holding a
//   goal, +10 dead-end boost, reset to p_copy on goal change (planner.cpp
//   setup/refresh). The FRACTIONAL part is pure tie-break noise: initialize()
//   assigns p[ids[i]] = (n-i)/(n+1) over a std::shuffle'd ids — an arbitrary
//   random permutation fixed at t=0. Exact ties in the double priorities
//   therefore (almost) never exist, so "permute equal-priority ties"
//   literally would be a no-op. Instead each restart RE-RANDOMIZES exactly
//   the tie-break component: jittered_priorities() keeps floor(priority)
//   (the semantic class) and replaces the fraction with a fresh seeded
//   permutation — diverse PIBT precedence among same-class agents, class
//   order provably intact.
//   The fraction is (perm[i] + 0.5)/(n + 1): the 0.5 offset puts restart
//   fractions on a half-grid that can never collide with the incumbent
//   k/(n+1) grid (p_copy resets for dummy-goal agents mid-rollout), keeping
//   every priority distinct -> std::sort stays a strict total order ->
//   deterministic rollouts (R5).
//
// Scoring (R1 — one unit, the one the rollout ranks with): get_gp_h
// guide-path distance in time-steps. score = sum_i (gp_h(start_i) -
// gp_h(end_i)) + kGoalBonus per agent whose block visits its current goal
// (counted once per agent: a task errand cannot complete twice within one
// block). kGoalBonus = 1000 steps dominates any realistic per-block
// h-progress difference (|progress per agent| <= num_steps, a few steps).
//
// Determinism (R5): seeds derive from (episode_index, restart_index) via a
// splitmix64 mix; mt19937 + std::shuffle. No wall clock feeds any decision
// — the clock is read only for the episode-deadline/margin check.
//
// This header is framework-free on purpose (tests/restart_racing_test.cpp
// compiles it standalone); the rollout wiring lives in planner.cpp.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <random>
#include <thread>
#include <vector>

#include "fw_realloc.h"
#include "op_objective.h"

namespace DPFork {
namespace Restarts {

// Opt-in gate (R3): the eval box sets no env vars, so OFF is production.
// Single source of truth — the [Knobs] banner and planner.cpp dispatch on
// THIS function (R2: never a duplicated reimplementation).
inline bool& map_default() {
    static bool d = false;
    return d;
}
inline bool enabled() {
    const char* p = std::getenv("LORR_RESTARTS");
    if (p != nullptr) {
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return true;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return false;
    }
    return map_default();
}

inline bool planner_enabled() {
    return enabled() || DPFork::FWRealloc::enabled();
}

// SA acceptance mode (LORR_SA) on top of the restart loop. Three-state env
// override: unset -> 0 (MapConfig.sa_anneal decides per map — L4 evidence
// documented in map_config.h), on/1 -> +1 (forced on), off/0 -> -1 (forced
// off). The [Knobs] banner prints this override via THIS function (R2:
// never a duplicated reimplementation); it reports "auto" for 0 because
// the effective state is map-dependent and an unconditional on/off would
// lie on sa_anneal maps (and break knob-verify).
inline int sa_override() {
    static const int v = [] {
        const char* p = std::getenv("LORR_SA");
        if (p == nullptr) return 0;
        if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
        if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
        return 0;
    }();
    return v;
}

// Effective SA mode: env override wins, else the per-map default. Only
// consulted inside the LORR_RESTARTS-gated path (R3: both knobs unset on
// the eval box -> neither layer runs).
inline bool sa_enabled(bool map_default) {
    const int o = sa_override();
    return o != 0 ? (o > 0) : map_default;
}

// Hard bound on restart rollouts per episode (budget safety net on top of
// the margin check below). SA mode shares this bound and the margin check
// verbatim — same budget envelope as plain restart racing. This is the
// DEFAULT restart count; LORR_RESTARTS_K (restarts_k()) overrides it.
constexpr int kMaxRestarts = 8;

// Number of restart rollouts per episode (STEP 6: LORR_RESTARTS_K, default
// kMaxRestarts=8). Raising K converts the parallel headroom into more
// candidates per episode (best-of-K diversity). The per-restart deadline-margin
// break (run_restart_racing) is the safety bound — K is the *attempted* count,
// not a budget guarantee. Clamped to [1, 1024] (an absurd upper bound that
// still bounds memory: the parallel path allocates K candidate vectors).
// OFF/default (env and map pin unset) -> 8, byte-identical to the shipped
// constant. Resolution order: LORR_RESTARTS_K env wins; else the per-map pin
// (MapConfig.restarts_k, set at planner init — orz ships 24); else 8. The env
// parse is cached once, the map default is consulted live so a pin applied
// after the first call still takes effect (the fw_jacobi lesson).
inline int& restarts_k_map_default() {
    static int d = 0;  // 0 = unset
    return d;
}

inline int restarts_k() {
    static const int env_k = [] {
        const char* e = std::getenv("LORR_RESTARTS_K");
        const int want = e != nullptr ? std::atoi(e) : 0;
        return want > 0 ? want : 0;
    }();
    int want = env_k > 0 ? env_k : restarts_k_map_default();
    if (want <= 0) want = kMaxRestarts;
    if (want < 1) want = 1;
    if (want > 1024) want = 1024;
    return want;
}

// Parallelize the (plain, best-of-K) restart racing across threads
// (LORR_RESTARTS_PAR, R3 default OFF). When ON (and the planner is in plain
// mode with congestion off — see planner.cpp run_restart_racing for the
// fallback conditions), the K independent restart rollouts run on
// min(K, hardware_concurrency) std::threads, each on its own RolloutCtx, and
// the main thread picks the best by the same accept rule. OFF: byte-identical
// to the sequential path (the CLOBBER-WAR guardrail — the eval box sets no env
// vars). Determinism is preserved: per-(episode,restart) seeds, no thread id in
// any decision (R5).
// Env override wins (three-state, cached); else the per-map pin
// (MapConfig.restarts_par — orz ships true). Live map-default consult, same
// resolution shape as restarts_k() above.
inline bool& restarts_par_map_default() {
    static bool d = false;
    return d;
}

inline bool restarts_par_enabled() {
    static const int env = [] {
        const char* p = std::getenv("LORR_RESTARTS_PAR");
        if (p == nullptr || *p == '\0') return -1;
        return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
    }();
    if (env >= 0) return env == 1;
    return restarts_par_map_default();
}

enum class ScoreMode {
    Block,
    Tput,
    Tput2,
};

// RF1 score arm. LORR_RACE_SCORE is the new string-valued selector:
// block|tput|tput2. The older LORR_RACE_TPUT=on remains a compatibility alias
// for tput when LORR_RACE_SCORE is unset.
inline ScoreMode score_mode() {
    static const ScoreMode v = [] {
        const char* mode = std::getenv("LORR_RACE_SCORE");
        if (mode != nullptr) {
            if (std::strcmp(mode, "tput2") == 0) return ScoreMode::Tput2;
            if (std::strcmp(mode, "tput") == 0) return ScoreMode::Tput;
            return ScoreMode::Block;
        }
        const char* p = std::getenv("LORR_RACE_TPUT");
        if (p != nullptr && (std::strcmp(p, "on") == 0 ||
                             std::strcmp(p, "1") == 0)) {
            return ScoreMode::Tput;
        }
        return ScoreMode::Block;
    }();
    return v;
}

// P1 winner-variant objective arm (legacy boolean view). OFF keeps the
// historical block_score control path; tput2 has its own view below.
inline bool throughput_objective_enabled() {
    return score_mode() == ScoreMode::Tput;
}

inline bool throughput_v2_objective_enabled() {
    return score_mode() == ScoreMode::Tput2;
}

inline const char* score_mode_name() {
    switch (score_mode()) {
        case ScoreMode::Tput:
            return "tput";
        case ScoreMode::Tput2:
            return "tput2";
        case ScoreMode::Block:
        default:
            return "block";
    }
}

// Worker count for the parallel restart race: min(restarts_k(),
// hardware_concurrency), overridable by LORR_RESTARTS_THREADS (clamped to
// [1, restarts_k()]). hardware_concurrency() may return 0 (unknown) -> 1.
inline int restarts_thread_count() {
    static const int v = [] {
        const int k = restarts_k();
        const char* e = std::getenv("LORR_RESTARTS_THREADS");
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

// SA schedule (L4 prescription). Temperature lives in SCORE units (R1):
// T0 = kSaT0Frac * |first block score|, decayed by kSaCool per iteration —
// at iteration 7 (the loop bound) T is ~32% of T0, so late iterations are
// near-greedy. Local move size: sa_swap_count pair swaps.
constexpr double kSaT0Frac = 0.02;
constexpr double kSaCool = 0.85;

// Score bonus per agent whose block reaches its current goal, in the same
// time-step units as get_gp_h (see header comment).
constexpr long long kGoalBonus = 1000;

// Deadline margin before launching one more restart:
// margin = min(50ms, remaining/10). Negative/zero remaining yields a
// non-positive margin, and the caller's `remaining <= margin` check stops.
inline long long margin_ms(long long remaining_ms) {
    return std::min<long long>(50, remaining_ms / 10);
}

// Seed for (episode, restart) — splitmix64 finalizer over a Weyl sequence.
// Deterministic, collision-resistant across both indices (R5).
inline std::uint32_t seed_for(long long episode_index, int restart_index) {
    std::uint64_t z = static_cast<std::uint64_t>(episode_index) *
                          0x9E3779B97F4A7C15ull +
                      static_cast<std::uint64_t>(restart_index) + 1ull;
    z ^= z >> 30;
    z *= 0xBF58476D1CE4E5B9ull;
    z ^= z >> 27;
    z *= 0x94D049BB133111EBull;
    z ^= z >> 31;
    return static_cast<std::uint32_t>(z ^ (z >> 32));
}

// Optional base-solution diversity probe (NOVEL_ARCHITECTURE_PROPOSALS §2).
// OFF preserves the historical initialize() seed exactly. ON derives the
// initial priority/rand seed from the same deterministic splitmix family used
// by restart workers; LORR_BASE_RESTART selects the restart-id arm for external
// A/B sweeps without introducing wall-clock entropy.
inline bool base_diversity_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_BASE_DIVERSITY");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline bool effective_base_diversity_enabled() {
    return base_diversity_enabled() || DPFork::FWRealloc::enabled();
}

inline int base_restart_index() {
    static const int v = [] {
        const char* p = std::getenv("LORR_BASE_RESTART");
        if (p == nullptr) return 0;
        const long x = std::strtol(p, nullptr, 10);
        return x < 0 ? 0 : static_cast<int>(x);
    }();
    return v;
}

inline std::uint32_t initial_base_seed(bool diversify,
                                       long long episode_index,
                                       int restart_index) {
    return diversify ? seed_for(episode_index, restart_index) : 0u;
}

inline std::uint32_t initial_base_seed() {
    return initial_base_seed(effective_base_diversity_enabled(), 0,
                             base_restart_index());
}

// Map a tie-break permutation onto the priority vector: keeps
// floor(base[i]) — the semantic priority class — and replaces the
// fractional tie-break with (perm[i] + 0.5)/(n + 1) on the half-grid (see
// header comment for why the half-grid can never collide with the
// incumbent k/(n+1) grid). Shared by both modes.
inline std::vector<double> apply_perm(const std::vector<double>& base,
                                      const std::vector<int>& perm) {
    const std::size_t n = base.size();
    std::vector<double> out(n);
    for (std::size_t i = 0; i < n; i++) {
        out[i] = std::floor(base[i]) +
                 (static_cast<double>(perm[i]) + 0.5) /
                     (static_cast<double>(n) + 1.0);
    }
    return out;
}

// Class-preserving tie-break permutation (see header comment): a fresh
// seeded permutation per restart — the plain (RRG-style) proposal rule.
inline std::vector<double> jittered_priorities(const std::vector<double>& base,
                                               std::uint32_t seed) {
    std::vector<int> perm(base.size());
    std::iota(perm.begin(), perm.end(), 0);
    std::mt19937 rng(seed);
    std::shuffle(perm.begin(), perm.end(), rng);
    return apply_perm(base, perm);
}

// Greedy seed for SA (L4: mandatory): the permutation whose apply_perm
// output reproduces the FIRST rollout's tie-break precedence exactly —
// perm0[i] = rank of frac(base[i]) among all agents. Fractions are
// pairwise distinct by construction (the k/(n+1) grid), so the rank is
// well-defined and the full priority ORDER (class + tie-break) is
// preserved bit-for-bit in ordering terms.
inline std::vector<int> identity_perm(const std::vector<double>& base) {
    const std::size_t n = base.size();
    std::vector<int> idx(n);
    std::iota(idx.begin(), idx.end(), 0);
    std::stable_sort(idx.begin(), idx.end(), [&base](int a, int b) {
        const double fa = base[a] - std::floor(base[a]);
        const double fb = base[b] - std::floor(base[b]);
        return fa < fb;
    });
    std::vector<int> perm(n);
    for (std::size_t r = 0; r < n; r++) {
        perm[static_cast<std::size_t>(idx[r])] = static_cast<int>(r);
    }
    return perm;
}

// SA local move size: K = max(2, n/64) pair swaps — small Hamming distance
// from the best-so-far permutation, unlike the fresh full shuffle above.
inline int sa_swap_count(std::size_t n) {
    return std::max<int>(2, static_cast<int>(n / 64));
}

// SA proposal: swap k random index pairs of the best-so-far permutation.
// Raw rng() draws with modulo (NOT std::shuffle / std distributions), so
// the unit test's fixed-seed table is portable: mt19937 output sequences
// are fully specified by the standard.
inline std::vector<int> perturbed_perm(const std::vector<int>& perm, int k,
                                       std::mt19937& rng) {
    std::vector<int> out = perm;
    if (out.empty()) return out;
    const std::uint32_t n = static_cast<std::uint32_t>(out.size());
    for (int j = 0; j < k; j++) {
        const std::uint32_t a = rng() % n;
        const std::uint32_t b = rng() % n;
        std::swap(out[a], out[b]);
    }
    return out;
}

// Uniform in [0, 1) from the top 24 bits of one raw mt19937 draw (same
// portability argument as perturbed_perm — no std distributions).
inline double u01(std::mt19937& rng) {
    return static_cast<double>(rng() >> 8) * (1.0 / 16777216.0);
}

// T0 = kSaT0Frac * |first block score|, floored at |score| = 1 so a zero
// first block still yields a positive temperature (R1: score units).
inline double sa_initial_temperature(long long first_score) {
    const long long mag =
        std::max<long long>(1, first_score < 0 ? -first_score : first_score);
    return kSaT0Frac * static_cast<double>(mag);
}

// Geometric cooling: T(iter) = T0 * kSaCool^iter.
inline double sa_temperature(double t0, int iter) {
    return t0 * std::pow(kSaCool, iter);
}

// Metropolis acceptance in score units (R1): better-or-equal always
// accepted; worse accepted with probability exp(delta / T). Pure so the
// unit test pins the math against a fixed table. NOTE: this drives only
// the CURRENT walk baseline — best-so-far retention is unconditional and
// lives with the caller.
inline bool sa_accept(long long score, long long current, double temperature,
                      double u) {
    if (score >= current) return true;
    if (temperature <= 0.0) return false;
    const double delta = static_cast<double>(score - current);
    return u < std::exp(delta / temperature);
}

// Block score in get_gp_h units (R1): guide-path progress plus the goal
// bonus, summed over agents. Pure so the unit test can pin the arithmetic.
inline long long block_score(const std::vector<int>& h_start,
                             const std::vector<int>& h_end,
                             const std::vector<unsigned char>& goal_reached) {
    long long s = 0;
    for (std::size_t i = 0; i < h_start.size(); i++) {
        s += static_cast<long long>(h_start[i]) -
             static_cast<long long>(h_end[i]);
        if (goal_reached[i]) s += kGoalBonus;
    }
    return s;
}

inline long long candidate_score(const std::vector<int>& h_start,
                                 const std::vector<int>& h_end,
                                 const std::vector<unsigned char>& goal_reached,
                                 int window, ScoreMode mode) {
    if (mode == ScoreMode::Tput)
        return OpObjective::round_throughput_score(h_start, h_end, window);
    if (mode == ScoreMode::Tput2)
        return OpObjective::round_throughput_score_v2(
            h_start, h_end, goal_reached, window);
    return block_score(h_start, h_end, goal_reached);
}

inline long long candidate_score(const std::vector<int>& h_start,
                                 const std::vector<int>& h_end,
                                 const std::vector<unsigned char>& goal_reached,
                                 int window, bool use_throughput) {
    return candidate_score(h_start, h_end, goal_reached, window,
                           use_throughput ? ScoreMode::Tput
                                          : ScoreMode::Block);
}

inline long long candidate_score(const std::vector<int>& h_start,
                                 const std::vector<int>& h_end,
                                 const std::vector<unsigned char>& goal_reached,
                                 int window) {
    return candidate_score(h_start, h_end, goal_reached, window, score_mode());
}

}  // namespace Restarts
}  // namespace DPFork
