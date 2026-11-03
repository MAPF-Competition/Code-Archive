#pragma once
// ============================================================================
// OP1 REAL-RUN PRODUCER (LORR_OPGEN_DUMP, default OFF) — docs/OP_TRACK_PLAN.md.
//
// OP0 found H-B (objective myopia) is the prime suspect for bare-EPIBT's mild,
// openness-monotone regression (rand -30% > maze -23% > warehouse -5%), and
// REFUTED H-C (epibt_flow_op is poison, not cure — guidance injected as a
// primary driver gridlocks, same shape as SM2(b) phi first-key -14%; guidance
// is a tie-level lever only).
//
// This producer emits, per restart-racing candidate block, several objective
// forms + a 2-WINDOW realized-throughput proxy, so scripts/opgen_corr.py can
// measure ON REAL DENSE PROXIES whether the current acceptance objective ranks
// candidates the way 2-window throughput does. Non-circular for block/o6/dist
// (none is a function of the realized proxy). Only the racing candidate SET has
// the completion variance a within-episode correlation needs, so the hook lives
// where run_one_restart returns its scored candidates (planner.cpp), emitted
// after the parallel join (race-free — each worker fills its own struct).
//
// Forms (all in get_gp_h step units, R1):
//   dist        = sum_i (h_start_i - h_end_i)                distance progress
//   block       = dist + kGoalBonus * (# in-block completions)   O5 block_score
//   o6          = sum_i power_i * (h_start_i - h_end_i)      weighted_progress
//                 power_i = N - rank(h_start desc)  (farther agent weighs more)
//   realized_2w = (# in-block completions) + (# not-yet-arrived agents whose
//                 h_end <= window, i.e. completable next window)  <- the proxy
//
// Header-only, framework-free (pure vectors/ints) so tests/op_gen_dump_test.cpp
// compiles standalone. Determinism (R5): pure integer arithmetic, no RNG.
// ============================================================================

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <ostream>
#include <vector>

#include "op_objective.h"

namespace DPFork {
namespace OpGenDump {

// Goal-completion bonus in the block-score form (matches restart_racing.h's
// kGoalBonus and objective_correlation_test's pin).
constexpr long long kGoalBonus = 1000;

inline bool enabled() {
    static const int v = [] {
        const char* p = std::getenv("LORR_OPGEN_DUMP");
        if (p == nullptr) return 0;
        return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
    }();
    return v != 0;
}

inline bool score_enabled() {
    static const int v = [] {
        const char* p = std::getenv("LORR_OPGEN_SCORE_LOG");
        if (p == nullptr) return 0;
        return (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) ? 1 : 0;
    }();
    return v != 0;
}

inline bool any_enabled() {
    return enabled() || score_enabled();
}

struct Forms {
    long long block = 0;
    long long tput = 0;
    long long tput2 = 0;
    long long o6 = 0;
    long long dist = 0;
    int realized_2w = 0;
};

// Pure computation from per-agent guide-path distance before/after the block,
// the in-block goal-completion flags, and the block window length.
inline Forms compute(const std::vector<int>& h_start,
                     const std::vector<int>& h_end,
                     const std::vector<unsigned char>& reached, int window) {
    Forms f;
    const int n = static_cast<int>(h_start.size());
    if (n == 0 || static_cast<int>(h_end.size()) != n ||
        static_cast<int>(reached.size()) != n) {
        return f;
    }

    // power_i = N - rank(h_start descending); stable on ties by agent index so
    // the weighting is deterministic (R5).
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(),
                     [&](int a, int b) { return h_start[a] > h_start[b]; });
    std::vector<int> power(n);
    for (int r = 0; r < n; ++r) power[order[r]] = n - r;

    int completions = 0;
    for (int i = 0; i < n; ++i) {
        const long long prog =
            static_cast<long long>(h_start[i]) - static_cast<long long>(h_end[i]);
        f.dist += prog;
        f.o6 += static_cast<long long>(power[i]) * prog;
        if (reached[i]) {
            ++completions;
        } else if (h_end[i] <= window) {
            ++f.realized_2w;  // completable next window
        }
    }
    f.realized_2w += completions;
    f.block = f.dist + kGoalBonus * completions;
    f.tput = OpObjective::round_throughput_score(h_start, h_end, window);
    f.tput2 = OpObjective::round_throughput_score_v2(
        h_start, h_end, reached, window);
    return f;
}

// One [OPGEN] row, exactly the contract scripts/opgen_corr.py parses.
inline void emit(std::ostream& out, int ep, int cand, const Forms& f) {
    out << "[OPGEN] ep=" << ep << " cand=" << cand
        << " block=" << f.block << " o6=" << f.o6 << " dist=" << f.dist
        << " realized=" << f.realized_2w << '\n';
}

inline void emit_score(std::ostream& out, int ep, int cand, const Forms& f) {
    out << "[OPGEN_SCORE] ep=" << ep << " cand=" << cand
        << " block=" << f.block << " tput=" << f.tput
        << " tput2=" << f.tput2 << " o6=" << f.o6
        << " dist=" << f.dist << " realized=" << f.realized_2w << '\n';
}

}  // namespace OpGenDump
}  // namespace DPFork
