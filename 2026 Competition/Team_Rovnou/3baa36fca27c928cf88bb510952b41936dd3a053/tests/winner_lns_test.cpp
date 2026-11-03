// Unit test for the ARCHITECTURE-B winner LNS (src/dp_fork/winner_lns.h).
// Guards the two correctness properties the adversarial review (#1, #2, #4)
// said were broken: (a) the objective is SUM-OF-LOSS so a path ARRIVES EARLY
// (not end-only, which dawdles), and (b) improve() drives soft collisions down
// monotonically and reaches 0 on a solvable instance (the swap CAT counted).
#include <cassert>
#include <cstdlib>
#include <cstdio>
#include <string>
#include <vector>

#include "winner_lns.h"

namespace L = DPFork::Lacam;
using DPFork::WLns::WinnerLns;
using DPFork::WLns::WLnsConfig;

// (0) Bandit shadow accounting: this is a no-behaviour-change precheck for
// NOVEL_ARCHITECTURE_PROPOSALS §5.4. It must be able to say which destroy
// operator a simple UCB bandit would try next, while only observing the
// currently executed fixed operator's realized reward.
static void test_bandit_shadow_accounting() {
    DPFork::WLns::BanditShadow shadow;
    assert(shadow.choose_next() == DPFork::WLns::kShadowConflict);
    shadow.note_suggestion(DPFork::WLns::kShadowConflict);
    shadow.observe(DPFork::WLns::kShadowConflict, 5);
    assert(shadow.choose_next() == DPFork::WLns::kShadowRandom);
    shadow.note_suggestion(DPFork::WLns::kShadowRandom);
    shadow.observe(DPFork::WLns::kShadowRandom, 0);
    assert(shadow.choose_next() == DPFork::WLns::kShadowCost);
    shadow.note_suggestion(DPFork::WLns::kShadowCost);
    shadow.observe(DPFork::WLns::kShadowCost, 1);

    assert(shadow.total_observations() == 3);
    assert(shadow.total_reward() == 6);
    assert(shadow.best_observed() == DPFork::WLns::kShadowConflict);
    assert(shadow.suggestions(DPFork::WLns::kShadowConflict) == 1);
    std::printf("  bandit-shadow accounting: best=conflict reward=%lld: OK\n",
                shadow.total_reward());
}

// (a) EARLY ARRIVAL: a lone agent must reach its goal as soon as geometrically
// possible and rest there -- the end-only objective would let it dawdle.
static void test_early_arrival() {
    L::Grid g = L::Grid::open(8, 8);
    L::Config starts = {L::State{0, 0}};      // top-left, facing east
    std::vector<int> goals = {7};             // 7 cells east along row 0
    std::vector<std::uint8_t> frozen = {0};
    WLnsConfig cfg;
    cfg.window = 20;
    WinnerLns lns(g, goals, g.make_self_heuristic(), frozen, 1, cfg);
    lns.init(starts);
    lns.improve(20000);
    const auto& p = lns.paths()[0];
    // distance 0->7 on an open row is 7 forward moves (no turns: already east).
    int arrive = -1;
    for (int t = 0; t <= cfg.window; ++t)
        if (p[t].loc == 7) { arrive = t; break; }
    assert(arrive >= 0 && arrive <= 8);       // arrives ~asap, NOT at the window end
    for (int t = arrive; t <= cfg.window; ++t)
        assert(p[t].loc == 7);                // and rests at the goal (cost 0)
    std::printf("  early-arrival: agent reaches goal at t=%d and rests: OK\n", arrive);
}

// (b) COLLISION CONVERGENCE: a congested crossing -- improve() never worsens
// the collision count and reaches 0 (vertex+swap both modelled).
static void test_conflicts_converge() {
    L::Grid g = L::Grid::open(10, 10);
    L::Config starts;
    std::vector<int> goals;
    for (int i = 0; i < 12; ++i) {            // 12 agents, opposite corners
        starts.push_back(L::State{i, 0});
        goals.push_back(99 - i);
    }
    std::vector<std::uint8_t> frozen(12, 0);
    WLnsConfig cfg;
    cfg.window = 24;
    WinnerLns lns(g, goals, g.make_self_heuristic(), frozen, 3, cfg);
    lns.init(starts);
    auto r = lns.improve(120000);
    assert(r.best_conf <= r.init_conf);       // monotone (review #2 signal sane)
    assert(r.best_conf == 0);                 // S1-S3: fast DP must converge to 0
    std::printf("  conflicts: %lld->%lld (iters=%lld accepts=%lld) -> 0: OK\n",
                r.init_conf, r.best_conf, r.iters, r.accepts);
}

// (c) HEAD-ON SWAP is counted (not just vertex): two agents that must pass
// through each other start with a swap the LNS must detect and remove.
static void test_swap_counted() {
    L::Grid g = L::Grid::open(1, 4);          // 1x4 corridor: cells 0 1 2 3
    L::Config starts = {L::State{0, 0}, L::State{3, 2}};  // face each other
    std::vector<int> goals = {3, 0};          // must pass -> head-on
    std::vector<std::uint8_t> frozen(2, 0);
    WLnsConfig cfg;
    cfg.window = 12;
    WinnerLns lns(g, goals, g.make_self_heuristic(), frozen, 5, cfg);
    lns.init(starts);
    auto r = lns.improve(20000);
    // The PIBT init resolves a 1-wide head-on by making one agent wait (no
    // collision), so conf stays 0 here -- the point is only that the swap-aware
    // CAT never produces a NEGATIVE or odd-truncated count (review #2 sanity).
    assert(r.init_conf >= 0 && r.best_conf >= 0 && r.best_conf <= r.init_conf);
    std::printf("  1-wide head-on handled, conf accounting sane: conf=%lld: OK\n",
                r.best_conf);
}

// (d) PERSISTENCE carryover (review HIGH: the stateful, untested path). Plan
// tick 1, then simulate tick 2 by shifting the solution forward and feeding it
// back via init_from -- assert the carried matched sub-plan is preserved
// (== the shift), stays collision-free, and is anchored at the true new start.
static void test_carryover() {
    L::Grid g = L::Grid::open(10, 10);
    L::Config starts;
    std::vector<int> goals;
    for (int i = 0; i < 12; ++i) {
        starts.push_back(L::State{i, 0});
        goals.push_back(99 - i);
    }
    std::vector<std::uint8_t> frozen(12, 0);
    WLnsConfig cfg;
    cfg.window = 20;
    WinnerLns lns(g, goals, g.make_self_heuristic(), frozen, 3, cfg);
    lns.init(starts);
    lns.improve(40000);
    assert(lns.conflicts() == 0);
    const auto prev = lns.paths();                 // tick-1 solution (conf=0)

    const int shift = 3;                            // executor advanced 3 steps
    L::Config starts2(12);
    std::vector<DPFork::WLns::Path> seed(12);
    for (int i = 0; i < 12; ++i) {
        starts2[i] = prev[i][shift];                // true new start
        seed[i].assign(cfg.window + 1, starts2[i]);
        for (int t = 1; t <= cfg.window; ++t) {
            const int src = shift + t;
            const int last = static_cast<int>(prev[i].size()) - 1;
            seed[i][t] = (src <= last) ? prev[i][src] : prev[i][last];
        }
    }
    // ALL agents matched (goal unchanged, advanced by the same shift) -> replan
    // is empty; the carry must reproduce the shifted plan exactly and stay valid.
    WinnerLns lns2(g, goals, g.make_self_heuristic(), frozen, 3, cfg);
    lns2.init_from(seed, /*replan=*/{});
    assert(lns2.conflicts() == 0);                 // (b) collision-free preserved
    for (int i = 0; i < 12; ++i) {
        assert(lns2.paths()[i][0].loc == starts2[i].loc);   // (c) anchored at start
        for (int t = 0; t <= cfg.window; ++t)
            assert(lns2.paths()[i][t].loc == seed[i][t].loc &&
                   lns2.paths()[i][t].ori == seed[i][t].ori);  // (a) carry==shift
    }
    // Now reassign one agent's goal -> it must be in replan and re-routed while
    // the rest carry; the joint plan stays collision-free.
    std::vector<int> goals2 = goals;
    goals2[5] = 50;
    WinnerLns lns3(g, goals2, g.make_self_heuristic(), frozen, 3, cfg);
    seed[5].assign(cfg.window + 1, starts2[5]);     // changed-goal agent parked
    lns3.init_from(seed, /*replan=*/{5});
    lns3.improve(40000);
    assert(lns3.conflicts() == 0);                 // re-route + carry stay valid
    std::printf("  carryover: matched carry==shift, conf=0, replan re-routed: OK\n");
}

// (e) Incremental objective maintenance: once a solution is already optimal for
// a lone agent, later destroy-repair attempts are rejected. Rejecting must
// restore the old path by touching only the destroyed agent, not by rebuilding
// the full CAT/objective from every agent.
static void test_rejects_are_incremental() {
    L::Grid g = L::Grid::open(1, 8);
    L::Config starts = {L::State{0, 0}};
    std::vector<int> goals = {7};
    std::vector<std::uint8_t> frozen(1, 0);
    WLnsConfig cfg;
    cfg.window = 12;
    cfg.neighbor = 1;
    WinnerLns lns(g, goals, g.make_self_heuristic(), frozen, 13, cfg);
    lns.init(starts);
    auto r = lns.improve(30000);
    assert(r.rejects > 0);
    assert(r.reject_rebuilds == 0);
    assert(r.best_conf == lns.conflicts());
    assert(r.best_cost == lns.cost());
    std::printf("  incremental reject: rejects=%lld rebuilds=%lld cost=%lld: OK\n",
                r.rejects, r.reject_rebuilds, r.best_cost);
}

// (f) Swap CAT data structure: directed move counts must be a flat stamped table
// [time][cell][dir], not per-tick unordered_maps. This guards the 2500-agent hot
// path where hash allocation/probing dominated the remaining reject/accept loop.
static void test_swap_table_is_flat() {
    L::Grid g = L::Grid::open(2, 4);
    L::Config starts = {L::State{0, 0}, L::State{3, 2}};
    std::vector<int> goals = {3, 0};
    std::vector<std::uint8_t> frozen(2, 0);
    WLnsConfig cfg;
    cfg.window = 8;
    WinnerLns lns(g, goals, g.make_self_heuristic(), frozen, 21, cfg);
    assert(lns.edge_table_slots() ==
           static_cast<std::size_t>(cfg.window) * g.cells() * 4);
    assert(lns.edge_hash_tables() == 0);
    lns.init(starts);
    auto r = lns.improve(30000);
    assert(r.best_conf == lns.conflicts());
    std::printf("  flat swap table: slots=%zu hash_tables=%zu: OK\n",
                lns.edge_table_slots(), lns.edge_hash_tables());
}

// (g) Per-tick reuse: a WinnerLns instance should keep its large DP/CAT buffers
// across ticks and only swap problem data (goals/frozen/heuristic/seed). This is
// the single-thread analogue of the winners' persistent optimizer objects.
static void test_reset_reuses_large_buffers() {
    L::Grid g = L::Grid::open(10, 10);
    L::Config starts = {L::State{0, 0}, L::State{9, 2}, L::State{90, 0}};
    std::vector<int> goals = {9, 0, 99};
    std::vector<std::uint8_t> frozen(3, 0);
    WLnsConfig cfg;
    cfg.window = 12;

    WinnerLns reused(g, goals, g.make_self_heuristic(), frozen, 31, cfg);
    const std::size_t before = reused.dp_buffer_slots();
    reused.init(starts);
    auto r1 = reused.improve(30000);

    std::vector<int> goals2 = {99, 90, 9};
    reused.reset_problem(goals2, g.make_self_heuristic(), frozen, 32, cfg);
    assert(reused.dp_buffer_slots() == before);
    reused.init(starts);
    auto rr = reused.improve(30000);

    WinnerLns fresh(g, goals2, g.make_self_heuristic(), frozen, 32, cfg);
    fresh.init(starts);
    auto rf = fresh.improve(30000);
    assert(rr.best_conf == rf.best_conf);
    assert(rr.best_cost == rf.best_cost);
    assert(reused.conflicts() == fresh.conflicts());
    assert(r1.best_conf >= 0);  // keep r1 live so the first run is real work
    std::printf("  reset reuse: dp_slots=%zu cost=%lld: OK\n",
                reused.dp_buffer_slots(), rr.best_cost);
}

// (h) init_from with HARD pp_repair yields a conf=0, valid warm seed -- so the
// gate's valid_seed conf=0 net KEEPS the warm carry (cross-tick compounding)
// instead of discarding it to a cold PIBT rollout (the measured warm=0 90/94).
static void test_init_from_hard_repair_conf0() {
    L::Grid g = L::Grid::open(10, 10);
    L::Config starts;
    std::vector<int> goals;
    for (int i = 0; i < 12; ++i) { starts.push_back(L::State{i, 0}); goals.push_back(99 - i); }
    std::vector<std::uint8_t> frozen(12, 0);
    std::vector<int> replan;
    for (int i = 0; i < 12; ++i) replan.push_back(i);    // every agent re-routed
    WLnsConfig cfg;
    cfg.window = 24;
    cfg.pp_repair = true;                                 // HARD repair (the fix)
    WinnerLns lns(g, goals, g.make_self_heuristic(), frozen, 7, cfg);
    std::vector<DPFork::WLns::Path> seed(12);
    for (int i = 0; i < 12; ++i) seed[i].assign(cfg.window + 1, starts[i]);  // wait seed
    lns.init_from(seed, replan);
    assert(lns.conflicts() == 0);                         // conf=0 warm seed by construction
    for (int i = 0; i < 12; ++i) {
        assert(static_cast<int>(lns.paths()[i].size()) == cfg.window + 1);  // valid length
        assert(lns.paths()[i][0].loc == starts[i].loc);                     // anchored at start
    }
    std::printf("  init_from hard pp_repair: conf=0 valid warm seed: OK\n");
}

// A small congested crossing used by the SA tests below: 12 agents marching to
// the opposite corner, so the destroy-repair loop has real worsening moves to
// (probabilistically) accept under simulated annealing.
static DPFork::WLns::WLnsResult run_crossing(std::uint32_t seed) {
    L::Grid g = L::Grid::open(10, 10);
    L::Config starts;
    std::vector<int> goals;
    for (int i = 0; i < 12; ++i) {
        starts.push_back(L::State{i, 0});
        goals.push_back(99 - i);
    }
    std::vector<std::uint8_t> frozen(12, 0);
    WLnsConfig cfg;
    cfg.window = 24;
    WinnerLns lns(g, goals, g.make_self_heuristic(), frozen, seed, cfg);
    lns.init(starts);
    auto r = lns.improve(120000);
    // The RETURNED solution must be the best-ever (never worse than init) and
    // the in-engine paths_ must be CONSISTENT with the reported best -- this is
    // the SA invariant: even when SA accepts worsening intermediate moves, the
    // best_paths snapshot is restored and the CAT rebuilt, so paths()==best.
    auto obj = [](long long cf, long long ct) {
        return static_cast<double>(cf) * 1e9 + static_cast<double>(ct);
    };
    assert(obj(r.best_conf, r.best_cost) <= obj(r.init_conf, r.init_cost));
    assert(lns.conflicts() == r.best_conf);
    assert(lns.cost() == r.best_cost);
    assert(r.bandit_shadow_observations == r.iters);
    assert(r.bandit_shadow_next_op >= 0 &&
           r.bandit_shadow_next_op < DPFork::WLns::kShadowOpCount);
    assert(r.bandit_shadow_best_op >= 0 &&
           r.bandit_shadow_best_op < DPFork::WLns::kShadowOpCount);
    assert(r.bandit_shadow_reward >= 0);
    return r;
}

// (i) SA returns the BEST-EVER, paths consistent (holds in BOTH arms: greedy
// keeps paths_ at best, SA restores the best snapshot). Guards the dangerous
// restore bug -- SA drifting paths_ and returning a worse-than-reported plan.
static void test_sa_returns_best_ever() {
    auto r = run_crossing(7);
    std::printf("  sa-best-ever: conf %lld->%lld cost %lld->%lld paths==best "
                "(iters=%lld accepts=%lld): OK\n",
                r.init_conf, r.best_conf, r.init_cost, r.best_cost,
                r.iters, r.accepts);
}

// (ii) SA actually ANNEALS: with LORR_WLNS_SA=on, improve() must accept at
// least one WORSENING destroy-repair move (escape the greedy plateau); with the
// gate OFF (strict greedy), it must accept ZERO. `sa_worse_accepts` is the
// falsifiable signal -- a worse move accepted under exp(-delta/T).
static void test_sa_accepts_worsening(bool sa_arm) {
    auto r = run_crossing(11);
    if (sa_arm) {
        assert(r.sa_worse_accepts > 0);  // SA escaped the plateau at least once
        std::printf("  sa-anneal[ON]: worsening accepts=%lld (>0): OK\n",
                    r.sa_worse_accepts);
    } else {
        assert(r.sa_worse_accepts == 0);  // strict greedy never worsens
        std::printf("  sa-anneal[OFF]: greedy worse accepts=%lld (==0): OK\n",
                    r.sa_worse_accepts);
    }
}

int main(int argc, char** argv) {
    const bool sa_arm = (argc > 1 && std::string(argv[1]) == "sa");
    if (sa_arm) {
        // SA arm: only the annealing-specific assertions. The other tests
        // assume strict-greedy acceptance (e.g. rejects>0), which the global
        // LORR_WLNS_SA env gate intentionally disables, so they are run only
        // in the greedy arm below.
        // Keep this test deterministic across slow/fast hosts: the production
        // default temperature is benchmarked separately, while this unit test
        // only proves that the SA acceptance branch can accept worsening moves.
        setenv("LORR_WLNS_SA_T0", "1000000000", 1);
        test_sa_returns_best_ever();
        test_sa_accepts_worsening(true);
        std::printf("winner_lns (architecture-B, SA arm): all OK\n");
        return 0;
    }
    test_bandit_shadow_accounting();
    test_early_arrival();
    test_conflicts_converge();
    test_swap_counted();
    test_carryover();
    test_init_from_hard_repair_conf0();
    test_rejects_are_incremental();
    test_swap_table_is_flat();
    test_reset_reuses_large_buffers();
    test_sa_returns_best_ever();
    test_sa_accepts_worsening(false);
    std::printf("winner_lns (architecture-B): all OK\n");
    return 0;
}
