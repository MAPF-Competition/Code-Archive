// ============================================================================
// race_lns.cpp -- pre-registered race harness: windowed-LNS (wlns) vs the PIBT
// family (pibt1, epibt) on the archetypes where an ANYTIME destroy-repair
// improvement loop is expected to refine the initial PIBT solution and exploit
// extra budget a one-shot sampler cannot.
//
// This is a SEPARATE driver from arena_main.cpp's tournament and from
// race_wlacam.cpp so the frozen instance_matrix() and the wlacam race stay
// untouched; it runs the pre-registered LNS budget sweep + paired seeds and
// prints the LNS-specific telemetry (iters/episode, best-vs-initial score
// improvement) that the improvement-loop thesis needs.
//
// PRE-REGISTERED MATRIX (do NOT move goalposts):
//   maps    : open8 (density sweep via agent count), corridor_strip,
//             mini_warehouse, maze16
//   cond    : nd (no delay), hd (p=0.02, dur 15-60)
//   budgets : 200us, 1000us, 5000us
//   seeds   : >= 8 paired (identical delay/task/start streams across planners)
//   planners: pibt1, epibt(3), wlns
//   metrics : throughput@budget, stuck30%, stretch_p50, compute_us/episode,
//             LNS iters/episode, best-vs-initial windowed score improvement
//
// PRE-REGISTERED GATES:
//   G-LNS1  wlns beats pibt1 by >= +10% throughput at b>=1000us on
//           mini_warehouse + open8 (the improvement-loop thesis -- it should
//           refine PIBT's solution meaningfully)
//   G-LNS2  wlns beats OR ties epibt at b=5000us (more budget = more LNS iters
//           = should overtake the one-shot sampler: the anytime advantage)
//   G-LNS3  no catastrophic loss at b=200us (graceful: few/zero LNS iters =>
//           falls back to the initial PP/PIBT solution, never worse than pibt1)
//
// VERIFY (printed): legal action streams (0 FW-into-wall = 0 invalid actions),
// determinism (bit-identical plan() output across repeated runs of the same
// snapshot), the anytime curve (does more budget help wlns?).
//
// House rules: C++17, stdlib only, deterministic, steady_clock budgets.
// ============================================================================

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "arena_grid.h"
#include "arena_maps.h"
#include "arena_metrics.h"
#include "arena_sim.h"
#include "arena_types.h"
#include "planners/epibt.h"
#include "planners/pibt1.h"
#include "planners/windowed_lns.h"

namespace {

using arena::AgentState;
using arena::Grid;
using arena::Metrics;
using arena::Planner;
using arena::RunTrace;
using arena::SimConfig;

#define RACE_CHECK(cond, msg)                                              \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, \
                        (msg));                                            \
            std::exit(1);                                                  \
        }                                                                  \
    } while (0)

// ----------------------------------------------------------------------------
// Planner factory (race contenders only)
// ----------------------------------------------------------------------------
std::unique_ptr<Planner> make_planner(const std::string& key) {
    if (key == "pibt1") return std::make_unique<arena::Pibt1Planner>();
    if (key == "epibt") return std::make_unique<arena::EPIBT3>();
    if (key == "wlns") return std::make_unique<arena::WindowedLNSPlanner>();
    return nullptr;
}

// ----------------------------------------------------------------------------
// Legal-action verifier + LNS telemetry sink. Wraps the real planner, counts
// any FW emitted from a state whose forward cell is a wall/off-grid (an
// "invalid action": the arena vetoes it forever, never a crash, but a correct
// planner must emit zero), and -- when wrapping wlns -- accumulates LNS
// iterations and best-vs-initial windowed score improvement per plan() call.
// ----------------------------------------------------------------------------
struct LegalCheckPlanner final : Planner {
    Planner* inner = nullptr;
    arena::WindowedLNSPlanner* lns = nullptr;  // non-null iff inner is wlns
    std::int64_t* invalid_count = nullptr;
    // LNS telemetry accumulators (only meaningful when lns != nullptr).
    std::int64_t iters_sum = 0;
    std::int64_t accepts_sum = 0;
    std::int64_t calls = 0;
    double initial_score_sum = 0.0;
    double best_score_sum = 0.0;

    const char* name() const override { return inner->name(); }
    void init(const Grid& g, int n, const SimConfig& c) override {
        inner->init(g, n, c);
    }
    arena::PlannerOutput plan(const arena::PlannerInput& in) override {
        arena::PlannerOutput o = inner->plan(in);
        if (lns != nullptr) {
            iters_sum += lns->last_iters();
            accepts_sum += lns->last_accepts();
            initial_score_sum += lns->last_initial_score();
            best_score_sum += lns->last_best_score();
            ++calls;
        }
        const Grid& g = *in.grid;
        const std::vector<AgentState>& st = *in.states;
        const int n = static_cast<int>(st.size());
        for (int i = 0; i < n && i < static_cast<int>(o.ops.size()); ++i) {
            int loc = st[static_cast<size_t>(i)].loc;
            int ori = st[static_cast<size_t>(i)].ori & 3;
            if (st[static_cast<size_t>(i)].mid_action()) {
                switch (st[static_cast<size_t>(i)].current_action) {
                    case arena::FW: {
                        const int nb = g.neighbor(loc, ori);
                        if (nb >= 0) loc = nb;
                        break;
                    }
                    case arena::CR: ori = (ori + 1) & 3; break;
                    case arena::CCR: ori = (ori + 3) & 3; break;
                    default: break;
                }
            }
            for (arena::Action a : o.ops[static_cast<size_t>(i)]) {
                if (a == arena::FW) {
                    const int nb = g.neighbor(loc, ori);
                    if (nb < 0) { ++(*invalid_count); }
                    else loc = nb;
                } else if (a == arena::CR) {
                    ori = (ori + 1) & 3;
                } else if (a == arena::CCR) {
                    ori = (ori + 3) & 3;
                }
            }
        }
        return o;
    }
};

// ----------------------------------------------------------------------------
// One race cell run (M fixed to 4 = the real 4-orientation kinematics with
// max_counter=4, the regime that matters). Mirrors race_wlacam.cpp cadence.
// ----------------------------------------------------------------------------
constexpr int kEpisodeSteps = 3;
constexpr int kCommitLen = 4;
constexpr int kRunSteps = 402;

struct CellResult {
    Metrics m;
    std::int64_t max_streak_ticks = 0;
    std::int64_t plan_calls = 1;
    std::int64_t invalid = 0;
    // LNS telemetry (zero for non-wlns).
    double iters_per_ep = 0.0;
    double accepts_per_ep = 0.0;
    double score_improve = 0.0;  // (initial - best) summed / calls
};

CellResult run_cell(const Grid& g, const std::string& key, int agents, bool hd,
                    int M, std::int64_t budget_us, std::uint64_t seed) {
    SimConfig cfg;
    cfg.max_counter = M;
    cfg.delay_p = hd ? 0.02 : 0.0;
    cfg.delay_dur_lo = 15;
    cfg.delay_dur_hi = 60;
    cfg.episode_ticks = kEpisodeSteps * M;
    cfg.commit_len = kCommitLen;
    cfg.budget_us = budget_us;
    cfg.seed = seed;
    cfg.total_ticks = static_cast<std::int64_t>(kRunSteps) * M;

    std::unique_ptr<Planner> inner = make_planner(key);
    RACE_CHECK(inner != nullptr, "unknown planner key");
    CellResult r;
    LegalCheckPlanner checker;
    checker.inner = inner.get();
    checker.lns = dynamic_cast<arena::WindowedLNSPlanner*>(inner.get());
    checker.invalid_count = &r.invalid;

    arena::TaskStream tasks(g, seed, agents);
    std::vector<AgentState> start = arena::make_start_states(g, agents, seed);
    RunTrace tr = arena::run_sim(g, cfg, std::move(start), tasks, checker);

    r.m = arena::compute_metrics(tr, g);
    for (std::int64_t s : tr.max_stuck_streak)
        r.max_streak_ticks = std::max(r.max_streak_ticks, s);
    r.plan_calls = std::max<std::int64_t>(1, tr.plan_calls);
    if (checker.lns != nullptr && checker.calls > 0) {
        const double c = static_cast<double>(checker.calls);
        r.iters_per_ep = static_cast<double>(checker.iters_sum) / c;
        r.accepts_per_ep = static_cast<double>(checker.accepts_sum) / c;
        r.score_improve =
            (checker.initial_score_sum - checker.best_score_sum) / c;
    }
    return r;
}

// ----------------------------------------------------------------------------
// Race definition / aggregation
// ----------------------------------------------------------------------------
struct RaceMap {
    std::string name;
    std::string text;
    int agents;
};

struct AggRow {
    double thr = 0, p50 = 0, stuck = 0, rot_per_cell = 0;
    std::int64_t us_per_ep = 0;
    int overruns = 0;
    std::int64_t invalid = 0;
    double iters_per_ep = 0, score_improve = 0;
    std::vector<double> thr_seeds;
};

AggRow aggregate(const Grid& g, const std::string& key, int agents, bool hd,
                 std::int64_t budget, int seeds) {
    AggRow a;
    std::int64_t us = 0, calls = 0;
    for (int s = 0; s < seeds; ++s) {
        CellResult r = run_cell(g, key, agents, hd, /*M=*/4, budget,
                                static_cast<std::uint64_t>(s + 1));
        a.thr += r.m.throughput;
        a.p50 += r.m.stretch_p50;
        a.stuck += r.m.stuck30_frac;
        a.rot_per_cell += r.m.rot_per_cell;
        us += r.m.compute_us_total;
        calls += r.plan_calls;
        a.overruns += r.m.overrun_count;
        a.invalid += r.invalid;
        a.iters_per_ep += r.iters_per_ep;
        a.score_improve += r.score_improve;
        a.thr_seeds.push_back(r.m.throughput);
    }
    const double ds = static_cast<double>(seeds);
    a.thr /= ds;
    a.p50 /= ds;
    a.stuck /= ds;
    a.rot_per_cell /= ds;
    a.iters_per_ep /= ds;
    a.score_improve /= ds;
    a.us_per_ep = us / std::max<std::int64_t>(1, calls);
    return a;
}

double pct_gain(double contender, double baseline) {
    if (baseline <= 1e-9) return contender > 1e-9 ? 999.0 : 0.0;
    return 100.0 * (contender - baseline) / baseline;
}

// Determinism probe: a planner is deterministic iff its OUTPUT (committed op
// streams) is bit-identical for identical inputs, independent of wall-clock
// jitter. We must NOT compare post-sim metrics (the overrun penalty is
// computed from MEASURED wall time). This runs plan() directly on a fixed
// synthetic snapshot many times and compares the emitted action strings.
bool deterministic_output(const Grid& g, const std::string& key, int agents,
                          std::int64_t budget) {
    std::vector<int> walk;
    for (int i = 0; i < g.size(); ++i)
        if (g.walkable(i)) walk.push_back(i);
    if (static_cast<int>(walk.size()) < agents) return true;  // n/a
    std::vector<AgentState> st(static_cast<size_t>(agents));
    std::vector<int> goals(static_cast<size_t>(agents));
    for (int i = 0; i < agents; ++i) {
        st[static_cast<size_t>(i)].loc =
            walk[static_cast<size_t>((i * 37) % walk.size())];
        st[static_cast<size_t>(i)].ori = i & 3;
        goals[static_cast<size_t>(i)] =
            walk[static_cast<size_t>((i * 101 + 5) % walk.size())];
    }
    auto sig_once = [&]() {
        std::unique_ptr<Planner> pl = make_planner(key);
        pl->init(g, agents, SimConfig{});
        arena::PlannerInput in;
        in.grid = &g;
        in.states = &st;
        in.goals = &goals;
        in.budget_us = budget;
        in.episode_commit_len = kCommitLen;
        in.rng_seed = 12345;
        arena::PlannerOutput o = pl->plan(in);
        std::string s;
        for (auto& row : o.ops) {
            for (arena::Action a : row) s.push_back(static_cast<char>('0' + a));
            s.push_back('|');
        }
        return s;
    };
    const std::string base = sig_once();
    for (int t = 0; t < 20; ++t)
        if (sig_once() != base) return false;
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    int seeds = 8;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--seeds" && i + 1 < argc) seeds = std::atoi(argv[++i]);
    }
    if (seeds < 8) seeds = 8;  // pre-registered minimum

    // PRE-REGISTERED instance matrix (the brief's: open8 density sweep,
    // corridor_strip, mini_warehouse, maze16).
    std::vector<RaceMap> maps = {
        {"open8", arena::open8_text(), 8},
        {"corridor_strip", arena::corridor_strip_text(), 10},
        {"mini_warehouse", arena::mini_warehouse_text(), 40},
        {"maze16", arena::maze16_text(), 12},
    };
    const std::vector<std::string> planners = {"pibt1", "epibt", "wlns"};
    const std::vector<std::int64_t> budgets = {200, 1000, 5000};

    // Connectivity + determinism preflight.
    std::printf("== PREFLIGHT ==\n");
    for (auto& mp : maps) {
        const Grid g = arena::parse_grid(mp.text);
        RACE_CHECK(arena::grid_connected(g),
                   "race map must be a single connected component");
        std::printf("  %-15s %dx%d  agents=%d  connected=OK\n", mp.name.c_str(),
                    g.rows, g.cols, mp.agents);
    }
    std::int64_t det_fail = 0;
    for (auto& mp : maps) {
        const Grid g = arena::parse_grid(mp.text);
        for (std::int64_t b : budgets) {
            if (!deterministic_output(g, "wlns", mp.agents, b)) {
                std::printf("    NONDET wlns output: %-15s @%lldus\n",
                            mp.name.c_str(), static_cast<long long>(b));
                ++det_fail;
            }
        }
    }
    std::printf("  determinism (wlns plan() output bit-identical, 21x runs "
                "all maps x budgets): %s\n\n",
                det_fail == 0 ? "PASS" : "FAIL");

    // ---- Full race table ----------------------------------------------------
    std::int64_t total_invalid_wlns = 0;
    // Gate accumulators: per (map,budget) gain of wlns vs pibt1/epibt.
    struct GateProbe {
        std::string map;
        std::int64_t budget;
        double g_vs_pibt = 0, g_vs_epibt = 0;
        double thr_wl = 0, thr_pibt = 0, thr_epibt = 0;
        double iters = 0, score_improve = 0;
    };
    std::vector<GateProbe> probes;
    // Anytime curve: mean wlns throughput per budget (across all maps/conds).
    std::vector<double> anytime_thr(budgets.size(), 0.0);
    std::vector<double> anytime_iters(budgets.size(), 0.0);
    std::vector<int> anytime_cnt(budgets.size(), 0);

    std::printf("== RACE TABLE (M=4 kinematics, %d paired seeds, "
                "402 steps/run, commit_len=4) ==\n",
                seeds);
    for (auto& mp : maps) {
        const Grid g = arena::parse_grid(mp.text);
        for (int hd = 0; hd <= 1; ++hd) {
            for (size_t bi = 0; bi < budgets.size(); ++bi) {
                const std::int64_t budget = budgets[bi];
                std::printf("\n--- %s | %s | budget=%lldus | agents=%d ---\n",
                            mp.name.c_str(), hd ? "hd" : "nd",
                            static_cast<long long>(budget), mp.agents);
                std::printf("  %-8s %9s %7s %9s %9s %9s %8s %7s %4s\n",
                            "planner", "thr", "p50", "stuck30%", "rot/cell",
                            "us/ep", "iters/ep", "invalid", "ovr");
                AggRow rows[3];
                for (int p = 0; p < 3; ++p) {
                    rows[p] = aggregate(g, planners[static_cast<size_t>(p)],
                                        mp.agents, hd != 0, budget, seeds);
                    std::printf(
                        "  %-8s %9.3f %7.2f %9.1f %9.3f %9lld %8.1f %7lld %4d\n",
                        planners[static_cast<size_t>(p)].c_str(), rows[p].thr,
                        rows[p].p50, 100.0 * rows[p].stuck, rows[p].rot_per_cell,
                        static_cast<long long>(rows[p].us_per_ep),
                        rows[p].iters_per_ep,
                        static_cast<long long>(rows[p].invalid),
                        rows[p].overruns);
                }
                const double gp = pct_gain(rows[2].thr, rows[0].thr);
                const double ge = pct_gain(rows[2].thr, rows[1].thr);
                std::printf("  wlns vs pibt1: %+.1f%%   vs epibt: %+.1f%%   "
                            "LNS score improve (init->best): %.3f\n",
                            gp, ge, rows[2].score_improve);
                total_invalid_wlns += rows[2].invalid;
                probes.push_back(GateProbe{mp.name, budget, gp, ge, rows[2].thr,
                                           rows[0].thr, rows[1].thr,
                                           rows[2].iters_per_ep,
                                           rows[2].score_improve});
                anytime_thr[bi] += rows[2].thr;
                anytime_iters[bi] += rows[2].iters_per_ep;
                ++anytime_cnt[bi];
            }
        }
    }

    // ---- Gate evaluation ----------------------------------------------------
    // Average the nd+hd probes for a (map,budget).
    auto avg_probe = [&](const std::string& map, std::int64_t budget,
                         double& gp, double& ge, double& iters,
                         double& improve) {
        double sp = 0, se = 0, si = 0, sm = 0;
        int cnt = 0;
        for (auto& pr : probes) {
            if (pr.map == map && pr.budget == budget) {
                sp += pr.g_vs_pibt;
                se += pr.g_vs_epibt;
                si += pr.iters;
                sm += pr.score_improve;
                ++cnt;
            }
        }
        if (cnt > 0) { gp = sp / cnt; ge = se / cnt; iters = si / cnt; improve = sm / cnt; }
        else { gp = ge = iters = improve = 0; }
    };

    std::printf("\n== GATE VERDICTS ==\n");
    // G-LNS1: wlns beats pibt1 by >= +10% at b>=1000us on mini_warehouse+open8.
    bool g1 = true;
    for (const std::string& m : {"mini_warehouse", "open8"}) {
        for (std::int64_t b : {1000LL, 5000LL}) {
            double gp, ge, it, im;
            avg_probe(m, b, gp, ge, it, im);
            const bool ok = gp >= 10.0;
            std::printf("  G-LNS1 %-14s @%lldus: vs pibt1 %+.1f%% "
                        "(need >= +10%%; iters/ep=%.0f)  %s\n",
                        m.c_str(), static_cast<long long>(b), gp, it,
                        ok ? "GO" : "NO-GO");
            g1 = g1 && ok;
        }
    }
    // G-LNS2: wlns beats OR ties epibt at b=5000us (anytime advantage). Tie
    // band = within -2% (one-sided: wlns must not LOSE by more than the seed
    // noise floor ~2%). Averaged over all four maps + both delay conditions.
    bool g2 = true;
    {
        double worst = 1e9;
        for (auto& pr : probes) {
            if (pr.budget == 5000) worst = std::min(worst, pr.g_vs_epibt);
        }
        // Per-map verdicts (transparency) + an aggregate gate.
        for (auto& mp : maps) {
            double gp, ge, it, im;
            avg_probe(mp.name, 5000, gp, ge, it, im);
            std::printf("  G-LNS2 %-14s @5000us: vs epibt %+.1f%% "
                        "(beat-or-tie, >= -2%%)\n",
                        mp.name.c_str(), ge);
        }
        const bool ok = worst >= -2.0;
        std::printf("  G-LNS2 (worst single cell vs epibt @5000us): %+.1f%% "
                    "(need >= -2%%)  %s\n",
                    worst, ok ? "GO" : "NO-GO");
        g2 = ok;
    }
    // G-LNS3: no catastrophic loss at b=200us vs pibt1 (graceful fallback to
    // the initial PP solution). Worst single cell vs pibt1 across all maps.
    bool g3 = true;
    {
        double worst = 1e9;
        for (auto& pr : probes) {
            if (pr.budget == 200) worst = std::min(worst, pr.g_vs_pibt);
        }
        const bool ok = worst >= -5.0;
        std::printf("  G-LNS3 (worst single cell vs pibt1 @200us): %+.1f%% "
                    "(need > -5%%)  %s\n",
                    worst, ok ? "GO" : "NO-GO");
        g3 = ok;
    }

    // ---- Anytime curve ------------------------------------------------------
    std::printf("\n== ANYTIME CURVE (mean wlns throughput + LNS iters/ep vs "
                "budget, over all maps x conds) ==\n");
    for (size_t bi = 0; bi < budgets.size(); ++bi) {
        const int c = std::max(1, anytime_cnt[bi]);
        std::printf("  budget=%5lldus : mean thr=%.3f   mean iters/ep=%.0f\n",
                    static_cast<long long>(budgets[bi]),
                    anytime_thr[bi] / c, anytime_iters[bi] / c);
    }
    {
        const double lo = anytime_thr[0] / std::max(1, anytime_cnt[0]);
        const double hi = anytime_thr[budgets.size() - 1] /
                          std::max(1, anytime_cnt[budgets.size() - 1]);
        std::printf("  anytime lift (5000us vs 200us): %+.1f%%  %s\n",
                    pct_gain(hi, lo),
                    hi > lo + 1e-6 ? "(more budget helps)"
                                   : "(more budget does NOT help)");
    }

    std::printf("\n== VERIFICATION ==\n");
    std::printf("  legal action streams: wlns invalid FW count = %lld "
                "(need 0)  %s\n",
                static_cast<long long>(total_invalid_wlns),
                total_invalid_wlns == 0 ? "PASS" : "FAIL");

    std::printf("\n== SUMMARY ==\n");
    std::printf("  G-LNS1 (mini_wh+open8 beat pibt1 >=+10%% @b>=1000) : %s\n",
                g1 ? "GO" : "NO-GO");
    std::printf("  G-LNS2 (beat-or-tie epibt @5000us)                : %s\n",
                g2 ? "GO" : "NO-GO");
    std::printf("  G-LNS3 (no catastrophe @200us vs pibt1)           : %s\n",
                g3 ? "GO" : "NO-GO");
    return 0;
}
