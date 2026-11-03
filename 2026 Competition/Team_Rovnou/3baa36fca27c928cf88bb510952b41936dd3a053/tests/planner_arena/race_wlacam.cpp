// ============================================================================
// race_wlacam.cpp -- pre-registered W3b race harness: windowed-LaCAM (wlacam)
// vs the PIBT family (pibt1, epibt) on the SMALL/DENSE archetypes where a
// LaCAM-class systematic search is expected to win (maze / rooms / random
// deadlock cells) and must not catastrophically lose where it shouldn't.
//
// This is a SEPARATE driver from arena_main.cpp's tournament so the frozen
// instance_matrix() stays untouched; it adds two archetypes the thesis needs
// (a 4-room + 1-cell-door map mirroring room-64-64-16, and a random-dense map)
// and runs the pre-registered budget sweep + paired seeds.
//
// PRE-REGISTERED MATRIX (do NOT move goalposts):
//   maps    : maze16, rooms (4x 15x15 + 1-cell doors), random_dense, open8
//   cond    : nd (no delay), hd (p=0.02, dur 15-60)
//   budgets : 200us, 1000us, 5000us
//   seeds   : >= 8 paired (identical delay/task/start streams across planners)
//   planners: pibt1, epibt(3), wlacam
//   metrics : throughput@budget, stuck30%, stretch_p50, compute_us/episode
//
// PRE-REGISTERED GATES:
//   G-WL1  wlacam beats pibt1 AND epibt by >= +10% throughput on maze16 + rooms
//          at budget >= 1000us  (the small-map specialist thesis)
//   G-WL2  no catastrophic loss (> -5%) on open8 vs the better of pibt1/epibt
//          (misclassification safety: dispatching wlacam must not hurt)
//   G-WL3  budget regime: wlacam still wins (>= +10% vs both) at 200us on
//          maze16 + rooms (the tight-budget question)
//
// VERIFY (printed): legal action streams (0 FW-into-wall = 0 invalid actions),
// determinism (bit-identical metrics across two runs of the same cell),
// rotation-realizer overhead (rot_per_cell vs the PIBT family).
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
#include "planners/alns.h"
#include "planners/elns.h"
#include "planners/epibt.h"
#include "planners/lacam.h"
#include "planners/pibt1.h"
#include "planners/wlacam.h"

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
// Two new archetypes (the thesis maps). Both single connected components
// (asserted at runtime via grid_connected()).
// ----------------------------------------------------------------------------
// rooms: a 31x31 grid of four 15x15 rooms separated by wall lines, joined by a
// single 1-cell door on each shared wall (mirrors room-64-64-16's structure:
// open rooms, pinch-point doors -- the classic PIBT door-deadlock cell).
std::string rooms_text() {
    const int RS = 15;           // room interior side
    const int N = 2 * RS + 1;    // 31: two rooms + the central wall line
    const int mid = RS;          // central wall row/col index = 15
    const int door = RS / 2;     // door offset inside a room half = 7
    std::string s;
    s.reserve(static_cast<size_t>(N) * (N + 1));
    for (int r = 0; r < N; ++r) {
        for (int c = 0; c < N; ++c) {
            bool wall = false;
            if (r == mid || c == mid) wall = true;  // the cross of walls
            // Punch 1-cell doors: on the central column at door-rows in each
            // room half, and on the central row at door-cols in each half.
            if (r == mid && (c == door || c == mid + 1 + door)) wall = false;
            if (c == mid && (r == door || r == mid + 1 + door)) wall = false;
            s.push_back(wall ? '@' : '.');
        }
        s.push_back('\n');
    }
    return s;
}

// random_dense: a 20x20 map with ~22% obstacles drawn from a FIXED offline
// seed, post-processed to a single connected component (any cell unreachable
// from the largest component is reopened). The dense scatter of single-cell
// blockers is the "random deadlock" archetype.
std::string random_dense_text() {
    const int N = 20;
    const double obstacle_p = 0.22;
    std::vector<std::uint8_t> walk(static_cast<size_t>(N * N), 1);
    std::mt19937 rng(0xC0FFEEu);  // FIXED offline seed: deterministic map
    for (int i = 0; i < N * N; ++i) {
        // raw draw, same primitive style as arena (no std distributions)
        const double u = static_cast<double>(rng() & 0xFFFFFFFFu) / 4294967296.0;
        if (u < obstacle_p) walk[static_cast<size_t>(i)] = 0;
    }
    // Ensure a single connected component: BFS from the first walkable cell,
    // reopen any walkable cell not reached, repeat until stable. (Reopening
    // can only grow the component, so this terminates quickly.)
    auto bfs_reach = [&](int src, std::vector<std::uint8_t>& seen) {
        std::fill(seen.begin(), seen.end(), 0);
        std::vector<int> q{src};
        seen[static_cast<size_t>(src)] = 1;
        for (size_t h = 0; h < q.size(); ++h) {
            const int loc = q[h], r = loc / N, c = loc % N;
            const int nb[4] = {r > 0 ? loc - N : -1, r < N - 1 ? loc + N : -1,
                               c > 0 ? loc - 1 : -1, c < N - 1 ? loc + 1 : -1};
            for (int k = 0; k < 4; ++k) {
                const int v = nb[k];
                if (v >= 0 && walk[static_cast<size_t>(v)] &&
                    !seen[static_cast<size_t>(v)]) {
                    seen[static_cast<size_t>(v)] = 1;
                    q.push_back(v);
                }
            }
        }
    };
    std::vector<std::uint8_t> seen(static_cast<size_t>(N * N), 0);
    for (int pass = 0; pass < N * N; ++pass) {
        int src = -1;
        for (int i = 0; i < N * N; ++i)
            if (walk[static_cast<size_t>(i)]) { src = i; break; }
        if (src < 0) break;
        bfs_reach(src, seen);
        bool all_reached = true;
        for (int i = 0; i < N * N; ++i) {
            if (walk[static_cast<size_t>(i)] && !seen[static_cast<size_t>(i)]) {
                walk[static_cast<size_t>(i)] = 1;  // already 1; reopen a wall
                // reopen a wall neighbor to bridge instead: open this cell's
                // 4-neighborhood walls toward the component.
                all_reached = false;
            }
        }
        // Bridge: for every unreached walkable cell, open one wall neighbor.
        if (!all_reached) {
            for (int i = 0; i < N * N; ++i) {
                if (walk[static_cast<size_t>(i)] && !seen[static_cast<size_t>(i)]) {
                    const int r = i / N, c = i % N;
                    const int nb[4] = {r > 0 ? i - N : -1, r < N - 1 ? i + N : -1,
                                       c > 0 ? i - 1 : -1, c < N - 1 ? i + 1 : -1};
                    for (int k = 0; k < 4; ++k) {
                        if (nb[k] >= 0 && seen[static_cast<size_t>(nb[k])]) {
                            walk[static_cast<size_t>(i)] = 1;  // keep open
                        }
                    }
                    // open the cell between i and a seen region by reopening a
                    // wall on the path: open i's first wall neighbor.
                    for (int k = 0; k < 4; ++k) {
                        if (nb[k] >= 0 && !walk[static_cast<size_t>(nb[k])]) {
                            walk[static_cast<size_t>(nb[k])] = 1;
                            break;
                        }
                    }
                }
            }
        } else {
            break;
        }
    }
    std::string s;
    s.reserve(static_cast<size_t>(N) * (N + 1));
    for (int r = 0; r < N; ++r) {
        for (int c = 0; c < N; ++c)
            s.push_back(walk[static_cast<size_t>(r * N + c)] ? '.' : '@');
        s.push_back('\n');
    }
    return s;
}

// ----------------------------------------------------------------------------
// Planner factory (race contenders only)
// ----------------------------------------------------------------------------
std::unique_ptr<Planner> make_planner(const std::string& key) {
    if (key == "pibt1") return std::make_unique<arena::Pibt1Planner>();
    if (key == "epibt") return std::make_unique<arena::EPIBT3>();
    if (key == "wlacam") return std::make_unique<arena::WLaCAMPlanner>();
    if (key == "lacam") return std::make_unique<arena::LacamPlanner>();
    if (key == "alns") return std::make_unique<arena::AlnsPlanner>();
    if (key == "elns") return std::make_unique<arena::ElnsPlanner>();
    return nullptr;
}

// ----------------------------------------------------------------------------
// Legal-action verifier: a thin Planner wrapper that runs the real planner and
// counts any FW emitted from a state whose forward cell is a wall/off-grid (an
// "invalid action": the arena vetoes it forever, never a crash, but a correct
// planner must emit zero). Verifies the rotation realizer's legal-stream
// invariant directly on emitted ops against the OBSERVED start states.
// ----------------------------------------------------------------------------
struct LegalCheckPlanner final : Planner {
    Planner* inner;
    std::int64_t* invalid_count;
    const char* name() const override { return inner->name(); }
    void init(const Grid& g, int n, const SimConfig& c) override {
        inner->init(g, n, c);
    }
    arena::PlannerOutput plan(const arena::PlannerInput& in) override {
        arena::PlannerOutput o = inner->plan(in);
        const Grid& g = *in.grid;
        const std::vector<AgentState>& st = *in.states;
        const int n = static_cast<int>(st.size());
        for (int i = 0; i < n && i < static_cast<int>(o.ops.size()); ++i) {
            // Replay the op row over the SETTLED start (loc, ori), tracking
            // orientation; any FW whose faced neighbor is a wall is invalid.
            int loc = st[static_cast<size_t>(i)].loc;
            int ori = st[static_cast<size_t>(i)].ori & 3;
            // settle through an in-progress op (same rule the planners use)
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
// One race cell run (mirrors arena_main run_cell; M fixed to 4 = the real
// 4-orientation kinematics with max_counter=4, the regime that matters).
// ----------------------------------------------------------------------------
constexpr int kEpisodeSteps = 3;
constexpr int kCommitLen = 4;
constexpr int kRunSteps = 402;

struct CellResult {
    Metrics m;
    std::int64_t max_streak_ticks = 0;
    std::int64_t plan_calls = 1;
    std::int64_t invalid = 0;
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
    checker.invalid_count = &r.invalid;

    arena::TaskStream tasks(g, seed, agents);
    std::vector<AgentState> start = arena::make_start_states(g, agents, seed);
    RunTrace tr = arena::run_sim(g, cfg, std::move(start), tasks, checker);

    r.m = arena::compute_metrics(tr, g);
    for (std::int64_t s : tr.max_stuck_streak)
        r.max_streak_ticks = std::max(r.max_streak_ticks, s);
    r.plan_calls = std::max<std::int64_t>(1, tr.plan_calls);
    return r;
}

// ----------------------------------------------------------------------------
// Race definition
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
    std::vector<double> thr_seeds;
};

AggRow aggregate(const Grid& g, const std::string& key, int agents, bool hd,
                 std::int64_t budget, int seeds) {
    AggRow a;
    std::int64_t us = 0, calls = 0;
    for (int s = 0; s < seeds; ++s) {
        CellResult r =
            run_cell(g, key, agents, hd, /*M=*/4, budget,
                     static_cast<std::uint64_t>(s + 1));
        a.thr += r.m.throughput;
        a.p50 += r.m.stretch_p50;
        a.stuck += r.m.stuck30_frac;
        a.rot_per_cell += r.m.rot_per_cell;
        us += r.m.compute_us_total;
        calls += r.plan_calls;
        a.overruns += r.m.overrun_count;
        a.invalid += r.invalid;
        a.thr_seeds.push_back(r.m.throughput);
    }
    const double ds = static_cast<double>(seeds);
    a.thr /= ds;
    a.p50 /= ds;
    a.stuck /= ds;
    a.rot_per_cell /= ds;
    a.us_per_ep = us / std::max<std::int64_t>(1, calls);
    return a;
}

double pct_gain(double contender, double baseline) {
    if (baseline <= 1e-9) return contender > 1e-9 ? 999.0 : 0.0;
    return 100.0 * (contender - baseline) / baseline;
}

// Determinism probe -- the CORRECT one: a planner is deterministic iff its
// OUTPUT (the committed op streams) is bit-identical for identical inputs,
// independent of wall-clock jitter. We must NOT compare post-sim metrics here:
// the sim's overrun penalty is computed from MEASURED wall time, so any
// planner that ever overruns budget_us produces jitter-dependent metrics even
// with bit-identical output. This probe runs plan() directly on a fixed
// synthetic snapshot many times and compares the emitted action strings.
bool deterministic_output(const Grid& g, const std::string& key, int agents,
                          std::int64_t budget) {
    // Fixed synthetic snapshot (independent of the sim): distinct walkable
    // start cells, rotating orientations, distinct goals.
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

    std::vector<RaceMap> maps = {
        {"maze16", arena::maze16_text(), 12},
        {"rooms", rooms_text(), 24},
        {"random_dense", random_dense_text(), 16},
        {"open8", arena::open8_text(), 8},
    };
    const std::vector<std::string> planners = {"pibt1", "epibt", "wlacam",
                                               "lacam", "alns", "elns"};
    const std::vector<std::int64_t> budgets = {200, 1000, 5000};

    // Connectivity + determinism preflight.
    std::printf("== PREFLIGHT ==\n");
    for (auto& mp : maps) {
        const Grid g = arena::parse_grid(mp.text);
        RACE_CHECK(arena::grid_connected(g),
                   "race map must be a single connected component");
        std::printf("  %-13s %dx%d  agents=%d  connected=OK\n", mp.name.c_str(),
                    g.rows, g.cols, mp.agents);
    }
    std::int64_t det_fail = 0;
    for (auto& mp : maps) {
        const Grid g = arena::parse_grid(mp.text);
        for (std::int64_t b : budgets) {
            const bool det = deterministic_output(g, "wlacam", mp.agents, b);
            if (!det) {
                std::printf("    NONDET wlacam output: %-13s @%lldus\n",
                            mp.name.c_str(), static_cast<long long>(b));
                ++det_fail;
            }
        }
    }
    std::printf("  determinism (wlacam plan() output bit-identical, 21x runs "
                "all maps x budgets): %s\n\n",
                det_fail == 0 ? "PASS" : "FAIL");

    // ---- Full race table ----------------------------------------------------
    std::int64_t total_invalid_wlacam = 0;
    std::int64_t total_invalid_lacam = 0;
    std::int64_t total_invalid_alns = 0;
    int lacam_wins_vs_best = 0, lacam_cells = 0;
    int alns_wins_vs_best = 0, alns_beats_epibt = 0;
    std::int64_t total_invalid_elns = 0;
    int elns_wins_vs_best = 0, elns_beats_epibt = 0, elns_beats_epibt_hi = 0,
        elns_cells_hi = 0;
    double rot_wlacam = 0, rot_pibt = 0, rot_epibt = 0;
    int rot_cells = 0;
    // Gate accumulators: per (map,budget) gain of wlacam vs both.
    struct GateProbe {
        std::string map;
        std::int64_t budget;
        double g_vs_pibt = 0, g_vs_epibt = 0;
        double thr_wl = 0, thr_pibt = 0, thr_epibt = 0;
    };
    std::vector<GateProbe> probes;

    std::printf("== RACE TABLE (M=4 kinematics, %d paired seeds, "
                "402 steps/run, commit_len=4) ==\n",
                seeds);
    for (auto& mp : maps) {
        const Grid g = arena::parse_grid(mp.text);
        for (int hd = 0; hd <= 1; ++hd) {
            for (std::int64_t budget : budgets) {
                std::printf(
                    "\n--- %s | %s | budget=%lldus | agents=%d ---\n",
                    mp.name.c_str(), hd ? "hd" : "nd",
                    static_cast<long long>(budget), mp.agents);
                std::printf("  %-8s %9s %7s %9s %9s %9s %7s %4s\n", "planner",
                            "thr", "p50", "stuck30%", "rot/cell", "us/ep",
                            "invalid", "ovr");
                AggRow rows[6];
                for (int p = 0; p < 6; ++p) {
                    rows[p] = aggregate(g, planners[static_cast<size_t>(p)],
                                        mp.agents, hd != 0, budget, seeds);
                    std::printf(
                        "  %-8s %9.3f %7.2f %9.1f %9.3f %9lld %7lld %4d\n",
                        planners[static_cast<size_t>(p)].c_str(), rows[p].thr,
                        rows[p].p50, 100.0 * rows[p].stuck, rows[p].rot_per_cell,
                        static_cast<long long>(rows[p].us_per_ep),
                        static_cast<long long>(rows[p].invalid),
                        rows[p].overruns);
                }
                // gains: wlacam (idx 2) vs pibt1 (0), epibt (1)
                const double gp = pct_gain(rows[2].thr, rows[0].thr);
                const double ge = pct_gain(rows[2].thr, rows[1].thr);
                std::printf("  wlacam vs pibt1: %+.1f%%   vs epibt: %+.1f%%\n",
                            gp, ge);
                // lacam (idx 3) vs pibt1 / epibt / wlacam -- the new contender.
                const double lp = pct_gain(rows[3].thr, rows[0].thr);
                const double le = pct_gain(rows[3].thr, rows[1].thr);
                const double lw = pct_gain(rows[3].thr, rows[2].thr);
                std::printf("  LACAM  vs pibt1: %+.1f%%   vs epibt: %+.1f%%   "
                            "vs wlacam: %+.1f%%\n",
                            lp, le, lw);
                total_invalid_lacam += rows[3].invalid;
                {
                    const double best_base =
                        std::max(rows[0].thr, std::max(rows[1].thr, rows[2].thr));
                    if (rows[3].thr >= best_base) ++lacam_wins_vs_best;
                    ++lacam_cells;
                }
                // alns (idx 4): the anytime-LNS contender -- the key question is
                // whether it overtakes the ONE-SHOT epibt, especially at high
                // budget where the improvement loop has room to run.
                const double ap = pct_gain(rows[4].thr, rows[0].thr);
                const double ae = pct_gain(rows[4].thr, rows[1].thr);
                const double al = pct_gain(rows[4].thr, rows[3].thr);
                std::printf("  ALNS   vs pibt1: %+.1f%%   vs epibt: %+.1f%%   "
                            "vs lacam: %+.1f%%\n",
                            ap, ae, al);
                total_invalid_alns += rows[4].invalid;
                {
                    const double best_base = std::max(
                        std::max(rows[0].thr, rows[1].thr),
                        std::max(rows[2].thr, rows[3].thr));
                    if (rows[4].thr >= best_base) ++alns_wins_vs_best;
                    if (rows[4].thr >= rows[1].thr) ++alns_beats_epibt;
                }
                // elns (idx 5): EPIBT-init + LNS = the winners' architecture.
                const double ep = pct_gain(rows[5].thr, rows[0].thr);
                const double ee = pct_gain(rows[5].thr, rows[1].thr);
                const double ea = pct_gain(rows[5].thr, rows[4].thr);
                std::printf("  ELNS   vs pibt1: %+.1f%%   vs epibt: %+.1f%%   "
                            "vs alns: %+.1f%%\n",
                            ep, ee, ea);
                total_invalid_elns += rows[5].invalid;
                {
                    const double best_base = std::max(
                        std::max(rows[0].thr, rows[1].thr),
                        std::max(std::max(rows[2].thr, rows[3].thr), rows[4].thr));
                    if (rows[5].thr >= best_base) ++elns_wins_vs_best;
                    if (rows[5].thr >= rows[1].thr) ++elns_beats_epibt;
                    if (budget >= 5000) {  // the high-budget regime (anytime room)
                        ++elns_cells_hi;
                        if (rows[5].thr >= rows[1].thr) ++elns_beats_epibt_hi;
                    }
                }
                total_invalid_wlacam += rows[2].invalid;
                rot_wlacam += rows[2].rot_per_cell;
                rot_pibt += rows[0].rot_per_cell;
                rot_epibt += rows[1].rot_per_cell;
                ++rot_cells;
                probes.push_back(GateProbe{mp.name, budget, gp, ge, rows[2].thr,
                                           rows[0].thr, rows[1].thr});
            }
        }
    }

    // ---- Gate evaluation ----------------------------------------------------
    auto gain_both_at = [&](const std::string& map, std::int64_t budget,
                            double& gp_out, double& ge_out) -> bool {
        bool found = false;
        gp_out = ge_out = 0;
        // Average the nd+hd probes for that (map,budget).
        double sp = 0, se = 0;
        int cnt = 0;
        for (auto& pr : probes) {
            if (pr.map == map && pr.budget == budget) {
                sp += pr.g_vs_pibt;
                se += pr.g_vs_epibt;
                ++cnt;
                found = true;
            }
        }
        if (cnt > 0) {
            gp_out = sp / cnt;
            ge_out = se / cnt;
        }
        return found;
    };

    std::printf("\n== GATE VERDICTS ==\n");
    // G-WL1: wlacam beats pibt1 AND epibt by >= +10% on maze16 + rooms at b>=1000
    bool g1 = true;
    for (const std::string& m : {"maze16", "rooms"}) {
        for (std::int64_t b : {1000LL, 5000LL}) {
            double gp, ge;
            gain_both_at(m, b, gp, ge);
            const bool ok = gp >= 10.0 && ge >= 10.0;
            std::printf("  G-WL1 %-7s @%lldus: vs pibt1 %+.1f%%, vs epibt %+.1f%% "
                        "(need both >= +10%%)  %s\n",
                        m.c_str(), static_cast<long long>(b), gp, ge,
                        ok ? "GO" : "NO-GO");
            g1 = g1 && ok;
        }
    }
    // G-WL2: no catastrophic loss (> -5%) on open8 vs the BETTER of pibt1/epibt.
    bool g2 = true;
    for (std::int64_t b : budgets) {
        // worst-case wlacam thr vs max(pibt1,epibt) across nd+hd at this budget
        double worst = 1e9;
        for (auto& pr : probes) {
            if (pr.map == "open8" && pr.budget == b) {
                const double better_base = std::max(pr.thr_pibt, pr.thr_epibt);
                worst = std::min(worst, pct_gain(pr.thr_wl, better_base));
            }
        }
        const bool ok = worst >= -5.0;
        std::printf("  G-WL2 open8  @%lldus: worst wlacam vs better-of-PIBT "
                    "%+.1f%% (need > -5%%)  %s\n",
                    static_cast<long long>(b), worst, ok ? "GO" : "NO-GO");
        g2 = g2 && ok;
    }
    // G-WL3: still wins (>= +10% vs both) at 200us on maze16 + rooms.
    bool g3 = true;
    for (const std::string& m : {"maze16", "rooms"}) {
        double gp, ge;
        gain_both_at(m, 200, gp, ge);
        const bool ok = gp >= 10.0 && ge >= 10.0;
        std::printf("  G-WL3 %-7s @200us: vs pibt1 %+.1f%%, vs epibt %+.1f%% "
                    "(need both >= +10%%)  %s\n",
                    m.c_str(), gp, ge, ok ? "GO" : "NO-GO");
        g3 = g3 && ok;
    }

    std::printf("\n== VERIFICATION ==\n");
    std::printf("  legal action streams: wlacam invalid FW count = %lld "
                "(need 0)  %s\n",
                static_cast<long long>(total_invalid_wlacam),
                total_invalid_wlacam == 0 ? "PASS" : "FAIL");
    std::printf("  legal action streams: LACAM  invalid FW count = %lld "
                "(need 0)  %s\n",
                static_cast<long long>(total_invalid_lacam),
                total_invalid_lacam == 0 ? "PASS" : "FAIL");
    std::printf("  LACAM beats best-of-{pibt1,epibt,wlacam}: %d / %d cells\n",
                lacam_wins_vs_best, lacam_cells);
    std::printf("  legal action streams: ALNS   invalid FW count = %lld "
                "(need 0)  %s\n",
                static_cast<long long>(total_invalid_alns),
                total_invalid_alns == 0 ? "PASS" : "FAIL");
    std::printf("  ALNS  beats ONE-SHOT epibt: %d / %d cells   | beats "
                "best-of-all: %d / %d\n",
                alns_beats_epibt, lacam_cells, alns_wins_vs_best, lacam_cells);
    std::printf("  legal action streams: ELNS   invalid FW count = %lld "
                "(need 0)  %s\n",
                static_cast<long long>(total_invalid_elns),
                total_invalid_elns == 0 ? "PASS" : "FAIL");
    std::printf("  ELNS (epibt-init+LNS) beats epibt: %d / %d all   | "
                "%d / %d at HIGH budget (5000us)   | beats best-of-all: %d\n",
                elns_beats_epibt, lacam_cells, elns_beats_epibt_hi,
                elns_cells_hi, elns_wins_vs_best);
    std::printf("  rotation-realizer overhead (mean rot/cell over all cells): "
                "wlacam=%.3f  pibt1=%.3f  epibt=%.3f\n",
                rot_wlacam / rot_cells, rot_pibt / rot_cells,
                rot_epibt / rot_cells);

    std::printf("\n== SUMMARY ==\n");
    std::printf("  G-WL1 (maze+rooms win @b>=1000) : %s\n", g1 ? "GO" : "NO-GO");
    std::printf("  G-WL2 (open8 no catastrophe)    : %s\n", g2 ? "GO" : "NO-GO");
    std::printf("  G-WL3 (tight-budget 200us win)  : %s\n", g3 ? "GO" : "NO-GO");
    return 0;
}
