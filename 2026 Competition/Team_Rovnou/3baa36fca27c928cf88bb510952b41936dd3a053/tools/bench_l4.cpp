// bench_l4: L4 window-optimizer bench (metric-design workflow, layer L4).
//
// Question answered in SECONDS, before any full simulation: is spending
// leftover per-episode planning budget on WINDOW OPTIMIZATION -- annealing
// over the joint per-agent op assignment -- actually efficient, compared to
// the no-optimizer greedy baseline and to cheap random-restart greedy?
//
// What it does:
//   1. SNAPSHOTS: deterministic frozen mid-episode states produced by the
//      Track D planner arena (tests/planner_arena, included not copied):
//      EPIBT3 drives run_sim() for N ticks; a capture shim records the
//      planner-visible observed() states + goals at the last episode
//      boundary. 7 snapshots: open8(24 agents), corridor_strip(20),
//      mini_warehouse(40), each at t=50 (early) and t=400 (congested),
//      plus an hd-delay variant (p=0.02, dur 15-60, the arena tournament's
//      hd arm) of mini_warehouse at t=400.
//   2. CANDIDATES: per agent, the 17 length-3 EPIBT ops
//      (planners/epibt.h epibt_detail::kOpTable + apply_actions +
//      reachable_headings -- included, not copied), wall-checked.
//   3. SCORE: sum over agents of h(now) - h(after-op), h = the EXACT
//      rotation-aware lower bound (arena_grid.h RotLbTable); h(after-op)
//      minimizes over the op's reachable terminal headings exactly like
//      EPIBT's op_h. Only conflict-free joint assignments count, under a
//      reservation table mirroring epibt.h collide(): vertex = same cell
//      same step (t=1..3), edge = opposite traversal swap; the t=0 layer
//      holds all start cells and feeds the t=1 edge test.
//      R1 (units): h, scores and deltas are ACTION-STEPS end to end.
//   4. OPTIMIZERS raced at budgets {200us, 1ms, 5ms, 20ms} per snapshot:
//        greedy   greedy-once: canonical priority order (h ascending, index
//                 tie-break, EPIBT's upri), first feasible best op = the
//                 no-optimizer baseline (budget-independent).
//        sa       simulated annealing over single-agent op swaps seeded
//                 from greedy-once: random agent, random alternative op,
//                 accept worse with exp(delta/T), geometric T decay over
//                 the run (the LoRR24 winner's recipe). Best-so-far kept.
//        rrg      random-restart greedy: re-randomized priority order per
//                 restart, keep the best -- the cheap alternative.
//      R5 (determinism): budgets map to FIXED iteration/restart counts
//      (kSaIters/kRrgRestarts below, calibrated so measured wall time on an
//      Apple M-class core lands near the label); measured us is printed
//      next to every cell so the labels stay honest on other machines.
//      All randomness = std::mt19937 seeded via arena::split_seed; raw
//      outputs only (no std distributions). Scores are bit-identical
//      across reruns by construction.
//   5. OUTPUT: per-snapshot table (optimizer x budget -> score, % over
//      greedy-once, measured us), order-noise sd (the spread of one-shot
//      greedy over 16 random priority orders -- the noise a window
//      optimizer must beat), throughput plausibility (% of agents whose op
//      change vs greedy also changes their 3-step CELL progress), summary
//      and a plain BUILD / DON'T BUILD verdict for the dp_fork L4 layer.
//   6. SELF-TESTS (always on, -O2 safe): snapshot regeneration checksum,
//      greedy-once bit-identical rerun, SA bit-identical rerun,
//      reservation validity on every accepted assignment (per-accept owner
//      check inside SA + full fresh-table joint validation of every
//      reported assignment), incremental-vs-recomputed score equality.
//
// Usage: bench_l4 [seed=12345]

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <vector>

#include "bench_common.h"  // now_us, Hash (tools-layer pattern)

#include "arena_grid.h"
#include "arena_maps.h"
#include "arena_sim.h"
#include "arena_types.h"
#include "planners/epibt.h"

// Never compiled out (unlike assert): self-tests must fire under -O2.
#define L4_CHECK(cond, msg)                                                  \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::fprintf(stderr, "SELF-TEST FAILED at %s:%d: %s\n",          \
                         __FILE__, __LINE__, (msg));                         \
            std::exit(1);                                                    \
        }                                                                    \
    } while (0)

namespace {

using arena::AgentState;
using arena::Grid;
using arena::epibt_detail::apply_actions;
using arena::epibt_detail::kOpTable;
using arena::epibt_detail::OpPath;
using arena::epibt_detail::reachable_headings;
using BenchCommon::Hash;
using BenchCommon::now_us;

constexpr int kOpLen = arena::epibt_detail::kOpLen;    // 3
constexpr int kNumOps = arena::epibt_detail::kNumOps;  // 17
constexpr int kIdxWWW = arena::epibt_detail::kIdxWWW;  // 16
constexpr int kHInf = 1 << 28;  // "unreachable" h sentinel (action-steps)

constexpr int kNumBudgets = 4;
const char* kBudgetName[kNumBudgets] = {"200us", "1ms", "5ms", "20ms"};
// R5: fixed work quanta per budget label (see file header). Calibrated on an
// Apple M-class core: SA iteration ~= 30ns, greedy restart ~= 0.5-1.1us at
// n = 20-40. Measured us is printed per cell.
const std::int64_t kSaIters[kNumBudgets] = {6000, 32000, 160000, 640000};
const int kRrgRestarts[kNumBudgets] = {250, 1200, 6000, 24000};
constexpr int kProductionBudget = 1;  // index of the production-like column
// SA temperature schedule (score deltas are small integers, +-1..4).
constexpr double kT0 = 3.0, kTend = 0.05;
constexpr int kNoiseRestarts = 16;  // order-noise sample (first rrg restarts)

inline std::size_t uz(int i) { return static_cast<std::size_t>(i); }

// ----------------------------------------------------------------------------
// 1. Snapshots: arena run with an EPIBT3 driver + capture shim
// ----------------------------------------------------------------------------
struct CapturePlanner final : arena::Planner {
    arena::EPIBT3 inner;
    std::vector<AgentState> last_states;
    std::vector<int> last_goals;
    std::int64_t calls = 0;

    const char* name() const override { return "l4_capture(EPIBT3)"; }
    void init(const Grid& grid, int num_agents,
              const arena::SimConfig& cfg) override {
        inner.init(grid, num_agents, cfg);
    }
    arena::PlannerOutput plan(const arena::PlannerInput& in) override {
        last_states = *in.states;  // observed() states, per arena contract
        last_goals = *in.goals;
        ++calls;
        return inner.plan(in);
    }
};

struct Spec {
    const char* label;
    const char* map;
    int agents;
    std::int64_t tick;
    bool hd;  // arena tournament's hd arm: p=0.02, dur 15-60
};

const Spec kSpecs[] = {
    {"open8_24a_t50", "open8", 24, 50, false},
    {"open8_24a_t400", "open8", 24, 400, false},
    {"corridor_20a_t50", "corridor_strip", 20, 50, false},
    {"corridor_20a_t400", "corridor_strip", 20, 400, false},
    {"warehouse_40a_t50", "mini_warehouse", 40, 50, false},
    {"warehouse_40a_t400", "mini_warehouse", 40, 400, false},
    {"warehouse_40a_t400_hd", "mini_warehouse", 40, 400, true},
};
constexpr int kNumSpecs = static_cast<int>(sizeof(kSpecs) / sizeof(kSpecs[0]));

struct Snapshot {
    std::string label;
    Grid grid;
    std::vector<AgentState> states;  // observed() at the boundary
    std::vector<int> goals;
};

// max_counter=1 keeps planner steps == sim ticks and guarantees counter==0
// at every boundary (no mid-action carry-over: the L4 problem is clean).
// episode_ticks=2 divides both snapshot times, commit_len=3 is the contract
// default ceil(2/1)+1 == EPIBT's op length. Budget is "huge" (unbudgeted
// runs per arena_sim contract) so EPIBT's internal clock gates never bite
// and the trajectory is deterministic.
Snapshot make_snapshot(const Spec& spec, std::uint64_t master_seed) {
    Snapshot s;
    s.label = spec.label;
    s.grid = arena::make_instance_grid(spec.map);
    L4_CHECK(arena::grid_connected(s.grid), "snapshot map must be connected");

    arena::SimConfig cfg;
    cfg.max_counter = 1;
    cfg.episode_ticks = 2;
    cfg.commit_len = 3;
    cfg.budget_us = 1000000000;  // unbudgeted (arena_sim asserts > 0)
    cfg.seed = arena::split_seed(master_seed, 100 + uz(spec.agents));
    cfg.total_ticks = spec.tick + 1;  // last boundary == spec.tick
    if (spec.hd) {
        cfg.delay_p = 0.02;
        cfg.delay_dur_lo = 15;
        cfg.delay_dur_hi = 60;
    }
    std::vector<AgentState> start =
        arena::make_start_states(s.grid, spec.agents, cfg.seed);
    arena::TaskStream tasks(s.grid, cfg.seed, spec.agents);
    CapturePlanner cap;
    const arena::RunTrace tr =
        arena::run_sim(s.grid, cfg, std::move(start), tasks, cap);
    L4_CHECK(tr.overrun_count == 0, "snapshot run must not overrun");
    L4_CHECK((cap.calls - 1) * cfg.episode_ticks == spec.tick,
             "last episode boundary must equal the snapshot tick");
    s.states = cap.last_states;
    s.goals = cap.last_goals;
    return s;
}

std::uint64_t snapshot_checksum(const Snapshot& s) {
    Hash h;
    for (std::size_t i = 0; i < s.states.size(); ++i) {
        h.add(s.states[i].loc);
        h.add(s.states[i].ori);
        h.add(s.states[i].delay_remaining);
        h.add(s.goals[i]);
    }
    return h.h;
}

// ----------------------------------------------------------------------------
// 2-3. Problem: per-agent ranked op candidates + scores
// ----------------------------------------------------------------------------
struct AgentCand {
    int op = kIdxWWW;                       // kOpTable index
    int cell[kOpLen + 1] = {-1, -1, -1, -1};  // occupied-cell path
    int h_after = 0;  // best-heading rot-lb after the op (action-steps)
    int score = 0;    // h_now - h_after (R1: action-steps)
    int cprog = 0;    // plain-cell progress d(goal,loc)-d(goal,cell[3])
};

struct AgentProb {
    int loc = -1, ori = 0, goal = -1;
    int h_now = 0;
    bool opt = false;                // false: forced stay (idle/unreachable)
    std::vector<AgentCand> cands;    // ranked by EPIBT's lexicographic key
    int www_ci = 0;                  // index of the WWW op in cands
};

struct Problem {
    std::string label;
    Grid grid;
    int n = 0, n_opt = 0, n_delayed = 0;
    std::vector<AgentProb> ag;
    std::vector<int> opt_idx;        // optimizable agents, canonical priority
};

Problem build_problem(const Snapshot& s) {
    Problem p;
    p.label = s.label;
    p.grid = s.grid;
    p.n = static_cast<int>(s.states.size());
    p.ag.resize(uz(p.n));
    std::map<int, arena::RotLbTable> rot;     // per-goal rotation-aware lb
    std::map<int, std::vector<int>> cellbfs;  // per-goal plain cell BFS
    for (int k = 0; k < p.n; ++k) {
        AgentProb& a = p.ag[uz(k)];
        a.loc = s.states[uz(k)].loc;
        a.ori = s.states[uz(k)].ori;
        a.goal = s.goals[uz(k)];
        if (s.states[uz(k)].delay_remaining > 0) ++p.n_delayed;
        // Delay flag is deliberately ignored for op assignment (EPIBT's own
        // delay blindness, planners/epibt.h Phase A comment); only counted.
        int h_now = kHInf;
        const arena::RotLbTable* rt = nullptr;
        const std::vector<int>* cb = nullptr;
        if (a.goal >= 0 && p.grid.walkable(a.goal)) {
            auto it = rot.find(a.goal);
            if (it == rot.end())
                it = rot.emplace(a.goal,
                                 arena::rot_lb_table_to_goal(p.grid, a.goal))
                         .first;
            rt = &it->second;
            auto ic = cellbfs.find(a.goal);
            if (ic == cellbfs.end())
                ic = cellbfs.emplace(a.goal, arena::bfs_dists(p.grid, a.goal))
                         .first;
            cb = &ic->second;
            const int v = rt->at(a.loc, a.ori);
            if (v >= 0) h_now = v;
        }
        a.h_now = (h_now == kHInf) ? 0 : h_now;
        a.opt = (h_now != kHInf);
        if (!a.opt) {  // forced stay: one zero-score WWW candidate
            AgentCand c;
            for (int t = 0; t <= kOpLen; ++t) c.cell[t] = a.loc;
            a.cands.push_back(c);
            a.www_ci = 0;
            continue;
        }
        // Enumerate the 17 EPIBT ops; rank with EPIBT's exact lexicographic
        // key (h_after, first-action class, table index) -- epibt.h select().
        std::vector<std::pair<std::int64_t, AgentCand>> ranked;
        for (int i = 0; i < kNumOps; ++i) {
            const auto& od = kOpTable[uz(i)];
            const OpPath path =
                apply_actions(p.grid, a.loc, a.ori, od.acts, kOpLen);
            if (!path.ok) continue;  // FW into a wall: op skipped
            int hs[4];
            const int m =
                reachable_headings(path.ori_final, od.free_slots, hs);
            int h_after = kHInf;
            for (int j = 0; j < m; ++j) {
                const int v = rt->at(path.cell[kOpLen], hs[j]);
                if (v >= 0) h_after = std::min(h_after, v);
            }
            if (h_after >= kHInf) continue;  // dead-end end state
            AgentCand c;
            c.op = i;
            for (int t = 0; t <= kOpLen; ++t) c.cell[t] = path.cell[t];
            c.h_after = h_after;
            c.score = h_now - h_after;
            c.cprog = (*cb)[uz(a.loc)] - (*cb)[uz(path.cell[kOpLen])];
            const std::int64_t key =
                ((static_cast<std::int64_t>(h_after) * 3 + od.cls) << 5) | i;
            ranked.emplace_back(key, c);
        }
        std::sort(ranked.begin(), ranked.end(),
                  [](const std::pair<std::int64_t, AgentCand>& x,
                     const std::pair<std::int64_t, AgentCand>& y) {
                      return x.first < y.first;
                  });
        a.cands.reserve(ranked.size());
        a.www_ci = -1;
        for (std::size_t ci = 0; ci < ranked.size(); ++ci) {
            a.cands.push_back(ranked[ci].second);
            if (ranked[ci].second.op == kIdxWWW)
                a.www_ci = static_cast<int>(ci);
        }
        L4_CHECK(a.www_ci >= 0, "WWW op must always be a candidate");
        ++p.n_opt;
    }
    // Canonical priority order: EPIBT's upri = h_now * (n+1) + index.
    p.opt_idx.reserve(uz(p.n_opt));
    for (int k = 0; k < p.n; ++k)
        if (p.ag[uz(k)].opt) p.opt_idx.push_back(k);
    std::sort(p.opt_idx.begin(), p.opt_idx.end(), [&p](int x, int y) {
        const std::int64_t ux =
            static_cast<std::int64_t>(p.ag[uz(x)].h_now) * (p.n + 1) + x;
        const std::int64_t uy =
            static_cast<std::int64_t>(p.ag[uz(y)].h_now) * (p.n + 1) + y;
        return ux < uy;
    });
    return p;
}

// ----------------------------------------------------------------------------
// Reservation table + joint assignment state
// (mirrors planners/epibt.h owner_at/res_set/collide -- semantics, not code;
//  those members are private to EPIBTPlanner, so the table is re-stated here
//  with the same dense epoch-stamped layout and the same conflict rules)
// ----------------------------------------------------------------------------
struct ResTable {
    int ncells = 0;
    std::uint32_t epoch = 0;
    std::vector<std::int32_t> owner;
    std::vector<std::uint32_t> stamp;

    void init(int nc) {
        ncells = nc;
        owner.assign(uz((kOpLen + 1) * nc), -1);
        stamp.assign(owner.size(), 0);
        epoch = 0;
    }
    void new_epoch() { ++epoch; }
    int at(int t, int c) const {
        const std::size_t i = uz(t * ncells + c);
        return stamp[i] == epoch ? owner[i] : -1;
    }
    void set(int t, int c, int k) {
        const std::size_t i = uz(t * ncells + c);
        stamp[i] = epoch;
        owner[i] = k;
    }
    void clear_if(int t, int c, int k) {
        const std::size_t i = uz(t * ncells + c);
        if (stamp[i] == epoch && owner[i] == k) owner[i] = -1;
    }
};

struct Joint {
    const Problem* p = nullptr;
    ResTable res;
    std::vector<int> chosen;   // cand index per agent (-1 = detached)
    std::int64_t total = 0;    // sum of chosen cand scores (action-steps)

    void init(const Problem& prob) {
        p = &prob;
        res.init(prob.grid.size());
        chosen.assign(uz(prob.n), -1);
    }
    const AgentCand& cand(int k) const {
        return p->ag[uz(k)].cands[uz(chosen[uz(k)])];
    }
    // Baseline joint assignment: everyone on its stay/WWW op. Mutually
    // conflict-free by construction (distinct start cells, nobody moves).
    void reset() {
        res.new_epoch();
        total = 0;
        for (int k = 0; k < p->n; ++k) {
            res.set(0, p->ag[uz(k)].loc, k);  // t=0 layer: never released
            chosen[uz(k)] = p->ag[uz(k)].www_ci;
        }
        for (int k = 0; k < p->n; ++k) {
            const AgentCand& c = cand(k);
            for (int t = 1; t <= kOpLen; ++t) {
                L4_CHECK(res.at(t, c.cell[t]) == -1,
                         "reset: stay layers must be free");
                res.set(t, c.cell[t], k);
            }
            total += c.score;
        }
    }
    // Conflict probe for a detached agent k (its own t>=1 layers removed).
    // Same rules as epibt.h collide(): vertex (same cell, same step) and
    // edge (opposite traversal of the same edge between t-1 and t).
    bool probe(int k, const AgentCand& c) const {
        for (int t = 1; t <= kOpLen; ++t) {
            const int v = res.at(t, c.cell[t]);
            if (v != -1 && v != k) return false;
            if (c.cell[t] != c.cell[t - 1]) {
                const int e = res.at(t - 1, c.cell[t]);
                if (e != -1 && e != k &&
                    p->ag[uz(e)].cands[uz(chosen[uz(e)])].cell[t] ==
                        c.cell[t - 1])
                    return false;
            }
        }
        return true;
    }
    void remove(int k) {  // detach k's op (keeps the t=0 start layer)
        const AgentCand& c = cand(k);
        for (int t = 1; t <= kOpLen; ++t) res.clear_if(t, c.cell[t], k);
        total -= c.score;
        chosen[uz(k)] = -1;
    }
    void place(int k, int ci) {  // attach candidate ci (probe()d by caller)
        chosen[uz(k)] = ci;
        const AgentCand& c = cand(k);
        for (int t = 1; t <= kOpLen; ++t) res.set(t, c.cell[t], k);
        total += c.score;
    }
};

std::uint64_t assignment_checksum(const Joint& js) {
    Hash h;
    for (int k = 0; k < js.p->n; ++k) {
        h.add(js.chosen[uz(k)]);
        h.add(js.cand(k).op);
    }
    h.add(js.total);
    return h.h;
}

// Full independent validation of a joint assignment: fresh table, vertex +
// edge rules re-checked from scratch, score recomputed (self-test 6).
void validate_assignment(const Problem& p, const std::vector<int>& chosen,
                         std::int64_t expect_score) {
    ResTable v;
    v.init(p.grid.size());
    v.new_epoch();
    std::int64_t tot = 0;
    for (int k = 0; k < p.n; ++k) {
        L4_CHECK(v.at(0, p.ag[uz(k)].loc) == -1, "validate: duplicate start");
        v.set(0, p.ag[uz(k)].loc, k);
    }
    for (int k = 0; k < p.n; ++k) {
        const AgentCand& c = p.ag[uz(k)].cands[uz(chosen[uz(k)])];
        for (int t = 1; t <= kOpLen; ++t) {
            L4_CHECK(v.at(t, c.cell[t]) == -1, "validate: vertex conflict");
            v.set(t, c.cell[t], k);
        }
        tot += c.score;
    }
    for (int k = 0; k < p.n; ++k) {
        const AgentCand& c = p.ag[uz(k)].cands[uz(chosen[uz(k)])];
        for (int t = 1; t <= kOpLen; ++t) {
            if (c.cell[t] == c.cell[t - 1]) continue;
            const int e = v.at(t - 1, c.cell[t]);
            if (e != -1 && e != k) {
                L4_CHECK(p.ag[uz(e)].cands[uz(chosen[uz(e)])].cell[t] !=
                             c.cell[t - 1],
                         "validate: edge swap conflict");
            }
        }
    }
    L4_CHECK(tot == expect_score, "validate: score mismatch");
}

// ----------------------------------------------------------------------------
// 4. Optimizers
// ----------------------------------------------------------------------------
// Greedy in the given priority order: first feasible best op per agent.
// WWW is always feasible after detaching (its stay layers were just freed
// and the rest of the joint set never claimed them), so this always commits.
std::int64_t run_greedy(Joint& js, const std::vector<int>& order) {
    js.reset();
    for (const int k : order) {
        const AgentProb& a = js.p->ag[uz(k)];
        js.remove(k);
        int picked = -1;
        for (int ci = 0; ci < static_cast<int>(a.cands.size()); ++ci) {
            if (js.probe(k, a.cands[uz(ci)])) {
                picked = ci;
                break;
            }
        }
        L4_CHECK(picked >= 0, "greedy: WWW must always be feasible");
        js.place(k, picked);
    }
    return js.total;
}

struct OptResult {
    std::int64_t score = 0;
    double meas_us = 0;
    std::vector<int> chosen;  // best assignment seen
};

// Simulated annealing over single-agent op swaps, seeded from the greedy
// state already loaded in js. Deterministic given (iters, seed).
OptResult run_sa(Joint& js, std::int64_t iters, std::uint32_t seed) {
    std::mt19937 rng(seed);
    const int nopt = static_cast<int>(js.p->opt_idx.size());
    OptResult r;
    r.chosen = js.chosen;
    r.score = js.total;
    if (nopt == 0 || iters <= 0) return r;
    double temp = kT0;
    const double decay =
        std::pow(kTend / kT0, 1.0 / static_cast<double>(iters));
    const double t0 = now_us();
    for (std::int64_t i = 0; i < iters; ++i, temp *= decay) {
        const int k =
            js.p->opt_idx[uz(static_cast<int>(rng() % uz(nopt)))];
        const AgentProb& a = js.p->ag[uz(k)];
        const int ci =
            static_cast<int>(rng() % a.cands.size());
        const int old_ci = js.chosen[uz(k)];
        if (ci == old_ci) continue;
        const std::int64_t old_score = js.cand(k).score;
        js.remove(k);
        const AgentCand& c = a.cands[uz(ci)];
        if (!js.probe(k, c)) {  // infeasible swap: restore
            js.place(k, old_ci);
            continue;
        }
        const std::int64_t delta = c.score - old_score;
        bool accept = delta >= 0;
        if (!accept) {
            const double u =
                static_cast<double>(rng() >> 8) * (1.0 / 16777216.0);
            accept = u < std::exp(static_cast<double>(delta) / temp);
        }
        js.place(k, accept ? ci : old_ci);
        if (accept) {
            // Self-test: reservation validity on every accepted assignment.
            for (int t = 1; t <= kOpLen; ++t)
                L4_CHECK(js.res.at(t, c.cell[t]) == k,
                         "sa: accepted op must own its reservation layers");
            if (js.total > r.score) {
                r.score = js.total;
                r.chosen = js.chosen;
            }
        }
    }
    r.meas_us = now_us() - t0;
    return r;
}

// Random-restart greedy: cumulative restart ladder, best kept; results are
// recorded at the kRrgRestarts checkpoints. Also samples the order-noise sd
// (population sd of the first kNoiseRestarts one-shot greedy scores).
void run_rrg(Joint& js, std::uint32_t seed, OptResult out[kNumBudgets],
             double* noise_sd) {
    std::mt19937 rng(seed);
    std::vector<int> order = js.p->opt_idx;
    const int m = static_cast<int>(order.size());
    std::vector<double> noise;
    std::int64_t best = INT64_MIN;
    std::vector<int> best_chosen;
    const double t0 = now_us();
    for (int r = 0; r < kRrgRestarts[kNumBudgets - 1]; ++r) {
        for (int i = m - 1; i >= 1; --i) {  // Fisher-Yates, raw mt19937
            const int j = static_cast<int>(rng() % uz(i + 1));
            std::swap(order[uz(i)], order[uz(j)]);
        }
        const std::int64_t sc = run_greedy(js, order);
        if (static_cast<int>(noise.size()) < kNoiseRestarts)
            noise.push_back(static_cast<double>(sc));
        if (sc > best) {
            best = sc;
            best_chosen = js.chosen;
        }
        for (int b = 0; b < kNumBudgets; ++b) {
            if (r + 1 == kRrgRestarts[b]) {
                out[b].score = best;
                out[b].chosen = best_chosen;
                out[b].meas_us = now_us() - t0;
            }
        }
    }
    double mean = 0;
    for (const double v : noise) mean += v;
    mean /= static_cast<double>(noise.size());
    double var = 0;
    for (const double v : noise) var += (v - mean) * (v - mean);
    *noise_sd = std::sqrt(var / static_cast<double>(noise.size()));
}

// ----------------------------------------------------------------------------
// 5. Reporting
// ----------------------------------------------------------------------------
struct Row {
    std::string label;
    int n = 0, n_opt = 0, n_delayed = 0;
    std::int64_t greedy = 0;
    double greedy_us = 0;
    OptResult sa[kNumBudgets];
    OptResult rrg[kNumBudgets];
    double noise_sd = 0;
    // throughput plausibility at the production budget vs greedy-once
    int changed_ops = 0;   // agents whose op differs from greedy-once
    int changed_cprog = 0; // ... and whose 3-step cell progress differs
};

double pct_over(std::int64_t score, std::int64_t base) {
    if (base == 0) return 0.0;
    return 100.0 * static_cast<double>(score - base) /
           static_cast<double>(base);
}

void fail(const char* msg) {
    std::fprintf(stderr, "SELF-TEST FAILED: %s\n", msg);
    std::exit(1);
}

}  // namespace

int main(int argc, char** argv) {
    std::uint64_t seed = 12345;
    if (argc >= 2) seed = std::strtoull(argv[1], nullptr, 10);
    std::printf("== bench_l4 L4 window-optimizer == seed=%llu  "
                "(score unit: action-steps of rot-aware lower-bound gain over "
                "a 3-step window)\n",
                static_cast<unsigned long long>(seed));
    std::printf("budgets map to fixed work quanta (R5 determinism): sa iters "
                "{%lld,%lld,%lld,%lld}, rrg restarts {%d,%d,%d,%d}; measured "
                "us printed per cell\n",
                static_cast<long long>(kSaIters[0]),
                static_cast<long long>(kSaIters[1]),
                static_cast<long long>(kSaIters[2]),
                static_cast<long long>(kSaIters[3]), kRrgRestarts[0],
                kRrgRestarts[1], kRrgRestarts[2], kRrgRestarts[3]);

    // --- Snapshots (deterministic; regeneration self-test on two of them) ---
    const double t_snap0 = now_us();
    std::vector<Snapshot> snaps;
    snaps.reserve(kNumSpecs);
    for (int i = 0; i < kNumSpecs; ++i)
        snaps.push_back(make_snapshot(kSpecs[i], seed));
    {
        const Snapshot a = make_snapshot(kSpecs[0], seed);
        if (snapshot_checksum(a) != snapshot_checksum(snaps[0]))
            fail("snapshot regeneration (nd) not deterministic");
        const Snapshot b = make_snapshot(kSpecs[kNumSpecs - 1], seed);
        if (snapshot_checksum(b) != snapshot_checksum(snaps[uz(kNumSpecs - 1)]))
            fail("snapshot regeneration (hd) not deterministic");
    }
    std::printf("snapshots: %d generated in %.0f ms (arena run_sim, EPIBT3 "
                "driver, max_counter=1, episode=2 ticks)\n\n",
                kNumSpecs, (now_us() - t_snap0) / 1000.0);

    std::vector<Row> rows;
    rows.reserve(kNumSpecs);
    for (int si = 0; si < kNumSpecs; ++si) {
        const Problem prob = build_problem(snaps[uz(si)]);
        Joint js;
        js.init(prob);

        Row row;
        row.label = prob.label;
        row.n = prob.n;
        row.n_opt = prob.n_opt;
        row.n_delayed = prob.n_delayed;

        // greedy-once (the no-optimizer baseline) + reproducibility test
        const double tg = now_us();
        row.greedy = run_greedy(js, prob.opt_idx);
        row.greedy_us = now_us() - tg;
        const std::uint64_t greedy_sum = assignment_checksum(js);
        std::vector<int> greedy_chosen = js.chosen;
        validate_assignment(prob, js.chosen, row.greedy);
        if (run_greedy(js, prob.opt_idx) != row.greedy ||
            assignment_checksum(js) != greedy_sum)
            fail("greedy-once not reproducible");

        // SA per budget (fresh greedy seed each run; deterministic seeds)
        for (int b = 0; b < kNumBudgets; ++b) {
            run_greedy(js, prob.opt_idx);
            row.sa[b] = run_sa(js, kSaIters[b],
                               static_cast<std::uint32_t>(arena::split_seed(
                                   seed, 5000 + uz(si) * 16 + uz(b))));
            validate_assignment(prob, row.sa[b].chosen, row.sa[b].score);
        }
        {  // SA bit-identical rerun (smallest budget)
            run_greedy(js, prob.opt_idx);
            const OptResult again =
                run_sa(js, kSaIters[0],
                       static_cast<std::uint32_t>(
                           arena::split_seed(seed, 5000 + uz(si) * 16)));
            if (again.score != row.sa[0].score ||
                again.chosen != row.sa[0].chosen)
                fail("sa not reproducible");
        }

        // RRG ladder + order-noise sd
        run_rrg(js,
                static_cast<std::uint32_t>(
                    arena::split_seed(seed, 6000 + uz(si))),
                row.rrg, &row.noise_sd);
        for (int b = 0; b < kNumBudgets; ++b)
            validate_assignment(prob, row.rrg[b].chosen, row.rrg[b].score);

        // Throughput plausibility: SA at the production budget vs greedy.
        for (const int k : prob.opt_idx) {
            const AgentCand& g =
                prob.ag[uz(k)].cands[uz(greedy_chosen[uz(k)])];
            const AgentCand& s = prob.ag[uz(k)]
                                     .cands[uz(row.sa[kProductionBudget]
                                                   .chosen[uz(k)])];
            if (g.op != s.op) {
                ++row.changed_ops;
                if (g.cprog != s.cprog) ++row.changed_cprog;
            }
        }

        // --- per-snapshot block ---
        std::printf("== %-22s n=%d opt=%d delayed=%d  greedy-once=%lld "
                    "(%.0f us)  order-noise-sd=%.2f\n",
                    row.label.c_str(), row.n, row.n_opt, row.n_delayed,
                    static_cast<long long>(row.greedy), row.greedy_us,
                    row.noise_sd);
        std::printf("   %-6s", "opt");
        for (int b = 0; b < kNumBudgets; ++b)
            std::printf(" %21s", kBudgetName[b]);
        std::printf("\n");
        std::printf("   %-6s", "sa");
        for (int b = 0; b < kNumBudgets; ++b)
            std::printf("  %5lld (%+5.1f%%) %5.0fus",
                        static_cast<long long>(row.sa[b].score),
                        pct_over(row.sa[b].score, row.greedy),
                        row.sa[b].meas_us);
        std::printf("\n");
        std::printf("   %-6s", "rrg");
        for (int b = 0; b < kNumBudgets; ++b)
            std::printf("  %5lld (%+5.1f%%) %5.0fus",
                        static_cast<long long>(row.rrg[b].score),
                        pct_over(row.rrg[b].score, row.greedy),
                        row.rrg[b].meas_us);
        std::printf("\n");
        std::printf("   plausibility@%s: op changed %d/%d agents, 3-step "
                    "cell progress changed %d/%d (%.0f%%)\n\n",
                    kBudgetName[kProductionBudget], row.changed_ops,
                    row.n_opt, row.changed_cprog, row.n_opt,
                    row.n_opt > 0 ? 100.0 * row.changed_cprog / row.n_opt
                                  : 0.0);
        rows.push_back(row);
    }

    // --- summary table ---
    std::printf("== SUMMARY (score; %% over greedy-once) ==\n");
    std::printf("%-22s %7s %6s |", "snapshot", "greedy", "sd");
    for (int b = 0; b < kNumBudgets; ++b)
        std::printf("  sa@%-5s", kBudgetName[b]);
    std::printf(" |");
    for (int b = 0; b < kNumBudgets; ++b)
        std::printf(" rrg@%-5s", kBudgetName[b]);
    std::printf("\n");
    for (const Row& r : rows) {
        std::printf("%-22s %7lld %6.2f |", r.label.c_str(),
                    static_cast<long long>(r.greedy), r.noise_sd);
        for (int b = 0; b < kNumBudgets; ++b)
            std::printf("   %+6.1f%%", pct_over(r.sa[b].score, r.greedy));
        std::printf(" |");
        for (int b = 0; b < kNumBudgets; ++b)
            std::printf("   %+6.1f%%", pct_over(r.rrg[b].score, r.greedy));
        std::printf("\n");
    }

    // --- verdict ---
    // Production translation: 1ms over n~20-40 agents = 25-50 us/agent.
    // dp_fork leftover-per-episode is ~0.2-0.5 s over 5-10k agents
    // = 20-100 us/agent, so the 1ms column is the production-like point.
    const int pb = kProductionBudget;
    int sig_sa = 0, sa_beats_rrg = 0;
    double mean_gain_sa = 0, mean_gain_rrg = 0;
    for (const Row& r : rows) {
        const double gsa =
            static_cast<double>(r.sa[uz(pb)].score - r.greedy);
        const double grr =
            static_cast<double>(r.rrg[uz(pb)].score - r.greedy);
        mean_gain_sa += gsa;
        mean_gain_rrg += grr;
        if (gsa > 2.0 * r.noise_sd) ++sig_sa;
        if (r.sa[uz(pb)].score > r.rrg[uz(pb)].score) ++sa_beats_rrg;
    }
    mean_gain_sa /= rows.size();
    mean_gain_rrg /= rows.size();
    std::printf("\n== VERDICT (production-like budget = %s; 1ms over n=20-40 "
                "agents ~ 25-50us/agent ~ dp_fork leftover 0.2-0.5s over "
                "5-10k agents) ==\n",
                kBudgetName[pb]);
    std::printf("sa  mean gain over greedy-once: %+.2f steps; significant "
                "(>2x order-noise sd) in %d/%d snapshots; beats rrg in %d/%d\n",
                mean_gain_sa, sig_sa, kNumSpecs, sa_beats_rrg, kNumSpecs);
    std::printf("rrg mean gain over greedy-once: %+.2f steps\n",
                mean_gain_rrg);
    for (const Row& r : rows) {
        std::printf("  %-22s sa@%s %+lld vs 2sd=%.1f %s | rrg %+lld | "
                    "cprog-change %.0f%%\n",
                    r.label.c_str(), kBudgetName[pb],
                    static_cast<long long>(r.sa[uz(pb)].score - r.greedy),
                    2.0 * r.noise_sd,
                    (static_cast<double>(r.sa[uz(pb)].score - r.greedy) >
                     2.0 * r.noise_sd)
                        ? "SIG"
                        : "noise",
                    static_cast<long long>(r.rrg[uz(pb)].score - r.greedy),
                    r.n_opt > 0 ? 100.0 * r.changed_cprog / r.n_opt : 0.0);
    }
    const bool build =
        sig_sa >= 4 && mean_gain_sa > mean_gain_rrg && mean_gain_sa > 1.0;
    const bool dont = sig_sa == 0;
    std::printf("L4 recommendation: %s\n",
                build ? "BUILD (annealing gain exceeds noise at the "
                        "production budget in most snapshots)"
                : dont ? "DON'T BUILD (annealing gain never exceeds "
                         "order-noise at the production budget)"
                       : "CONDITIONAL (gain exceeds noise only in some "
                         "regimes; see per-snapshot lines)");

    std::printf("SELF-TESTS: OK\n");
    return 0;
}
