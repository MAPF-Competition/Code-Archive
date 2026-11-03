#pragma once
// ============================================================================
// arena_metrics.h -- computes every arena::Metrics field from a RunTrace
// (arena_sim.h) and provides the paired-seed comparison helper (mean diff,
// 95% t-interval via a small inline t-table, exact two-sided sign test).
//
// Determinism: pure functions of their inputs; no randomness, no clocks.
// ============================================================================

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "arena_grid.h"
#include "arena_sim.h"
#include "arena_types.h"

namespace arena {

// ----------------------------------------------------------------------------
// Nearest-rank percentile (contract Metrics: stretch_p50/p90).
// rank = ceil(pct/100 * N), 1-based; empty input -> 0.0.
// ----------------------------------------------------------------------------
inline double nearest_rank_percentile(std::vector<double> v, double pct) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const double n = static_cast<double>(v.size());
    size_t rank = static_cast<size_t>(std::ceil(pct / 100.0 * n));
    if (rank < 1) rank = 1;
    if (rank > v.size()) rank = v.size();
    return v[rank - 1];
}

// ----------------------------------------------------------------------------
// Metrics from one run trace (definitions: arena_types.h Metrics block)
// ----------------------------------------------------------------------------
inline Metrics compute_metrics(const RunTrace& tr, const Grid& grid) {
    Metrics m;
    const double agents = static_cast<double>(std::max(1, tr.num_agents));
    const double kiloticks = static_cast<double>(tr.total_ticks) / 1000.0;

    // throughput = errands / agent / 1000 ticks
    m.throughput = kiloticks > 0.0
                       ? static_cast<double>(tr.errands_done) / agents / kiloticks
                       : 0.0;

    // stretch: actual_ticks / (lb_steps * max_counter) over completed
    // segments, rotation-aware exact lower bound, lb_steps == 0 excluded.
    std::vector<double> ratios;
    ratios.reserve(tr.segments.size());
    for (const SegmentRecord& sg : tr.segments) {
        const int lb = rot_lb_steps(grid, sg.start_loc, sg.start_ori, sg.goal);
        if (lb <= 0) continue;  // unreachable (-1) can't complete; 0 excluded
        const double lb_ticks = static_cast<double>(lb) * static_cast<double>(tr.max_counter);
        const double actual = static_cast<double>(sg.end_tick - sg.start_tick);
        ratios.push_back(actual / lb_ticks);
    }
    m.stretch_p50 = nearest_rank_percentile(ratios, 50.0);
    m.stretch_p90 = nearest_rank_percentile(ratios, 90.0);

    // wait_frac = zero-progress agent-ticks / goal-active agent-ticks
    m.wait_frac = tr.goal_ticks > 0
                      ? static_cast<double>(tr.no_progress_ticks) /
                            static_cast<double>(tr.goal_ticks)
                      : 0.0;

    // stuck30: agents whose longest unchanged-loc streak (goal active)
    // reached 30 planner steps = 30 * max_counter ticks.
    const std::int64_t threshold = 30LL * static_cast<std::int64_t>(tr.max_counter);
    int stuck = 0;
    for (const std::int64_t s : tr.max_stuck_streak) {
        if (s >= threshold) ++stuck;
    }
    m.stuck30_frac = static_cast<double>(stuck) / agents;

    // churn = discarded-before-start ops / committed ops
    m.churn_frac = tr.ops_committed > 0
                       ? static_cast<double>(tr.ops_discarded) /
                             static_cast<double>(tr.ops_committed)
                       : 0.0;

    // rotation overhead per completed cell move
    m.rot_per_cell = static_cast<double>(tr.rot_done) /
                     static_cast<double>(std::max<std::int64_t>(1, tr.fw_done));

    m.overrun_count = tr.overrun_count;
    m.compute_us_total = tr.compute_us_total;
    return m;
}

// ----------------------------------------------------------------------------
// Paired-seed comparison (same seeds, planner A vs planner B)
// ----------------------------------------------------------------------------
// Two-sided 95% critical values of Student's t (alpha/2 = 0.025). Step table:
// the entry for the largest tabulated df <= requested df is used (slightly
// conservative between rows), 1.960 beyond df 120.
inline double t_critical_975(int df) {
    static const struct { int df; double t; } table[] = {
        {1, 12.706}, {2, 4.303}, {3, 3.182}, {4, 2.776}, {5, 2.571},
        {6, 2.447},  {7, 2.365}, {8, 2.306}, {9, 2.262}, {10, 2.228},
        {11, 2.201}, {12, 2.179}, {13, 2.160}, {14, 2.145}, {15, 2.131},
        {16, 2.120}, {17, 2.110}, {18, 2.101}, {19, 2.093}, {20, 2.086},
        {21, 2.080}, {22, 2.074}, {23, 2.069}, {24, 2.064}, {25, 2.060},
        {26, 2.056}, {27, 2.052}, {28, 2.048}, {29, 2.045}, {30, 2.042},
        {40, 2.021}, {60, 2.000}, {120, 1.980},
    };
    if (df < 1) return 0.0;
    double t = 1.960;  // df > 120
    for (const auto& row : table) {
        if (df >= row.df) t = row.t;
        else break;
    }
    return t;
}

struct PairedCompare {
    int n = 0;             // number of paired observations (seeds)
    double mean_a = 0.0;
    double mean_b = 0.0;
    double mean_diff = 0.0;  // mean of (a[i] - b[i]); > 0 means A larger
    double sd_diff = 0.0;    // sample sd of the differences (n-1 denominator)
    double t_stat = 0.0;     // mean_diff / (sd_diff / sqrt(n)); 0 if sd == 0
    double ci_lo = 0.0;      // 95% paired-t CI on mean_diff
    double ci_hi = 0.0;
    int wins_a = 0;          // #(a[i] > b[i])
    int wins_b = 0;          // #(a[i] < b[i])
    int ties = 0;
    double sign_p = 1.0;     // exact two-sided binomial sign test, ties dropped
};

// Exact two-sided sign-test p-value: 2 * P(X <= min(wins)) for
// X ~ Binomial(wins_a + wins_b, 1/2), clamped to [0, 1]; 1.0 if no non-ties.
inline double sign_test_p(int wins_a, int wins_b) {
    const int m = wins_a + wins_b;
    if (m == 0) return 1.0;
    const int k = std::min(wins_a, wins_b);
    double tail = 0.0;
    for (int i = 0; i <= k; ++i) {
        const double log_term = std::lgamma(static_cast<double>(m) + 1.0) -
                                std::lgamma(static_cast<double>(i) + 1.0) -
                                std::lgamma(static_cast<double>(m - i) + 1.0) -
                                static_cast<double>(m) * std::log(2.0);
        tail += std::exp(log_term);
    }
    return std::min(1.0, 2.0 * tail);
}

// a[i] and b[i] must be the SAME metric from runs with the SAME seed (and
// instance), differing only in the planner -- the whole point of the frozen
// split_seed streams is that the delay/task/start draws then cancel out.
inline PairedCompare paired_compare(const std::vector<double>& a,
                                    const std::vector<double>& b) {
    PairedCompare r;
    const size_t n = std::min(a.size(), b.size());  // callers should pass equal sizes
    r.n = static_cast<int>(n);
    if (n == 0) return r;

    double sum_a = 0.0, sum_b = 0.0, sum_d = 0.0;
    for (size_t i = 0; i < n; ++i) {
        sum_a += a[i];
        sum_b += b[i];
        const double d = a[i] - b[i];
        sum_d += d;
        if (d > 0.0) ++r.wins_a;
        else if (d < 0.0) ++r.wins_b;
        else ++r.ties;
    }
    const double dn = static_cast<double>(n);
    r.mean_a = sum_a / dn;
    r.mean_b = sum_b / dn;
    r.mean_diff = sum_d / dn;

    if (n >= 2) {
        double ss = 0.0;
        for (size_t i = 0; i < n; ++i) {
            const double d = (a[i] - b[i]) - r.mean_diff;
            ss += d * d;
        }
        r.sd_diff = std::sqrt(ss / (dn - 1.0));
        const double se = r.sd_diff / std::sqrt(dn);
        const double tc = t_critical_975(static_cast<int>(n) - 1);
        if (se > 0.0) {
            r.t_stat = r.mean_diff / se;
            r.ci_lo = r.mean_diff - tc * se;
            r.ci_hi = r.mean_diff + tc * se;
        } else {  // all differences identical: degenerate CI at the point
            r.t_stat = 0.0;
            r.ci_lo = r.mean_diff;
            r.ci_hi = r.mean_diff;
        }
    } else {  // n == 1: no spread information
        r.ci_lo = r.mean_diff;
        r.ci_hi = r.mean_diff;
    }
    r.sign_p = sign_test_p(r.wins_a, r.wins_b);
    return r;
}

}  // namespace arena
