// Unit test for the PARALLEL winner LNS (src/dp_fork/parallel_lns.h).
// TDD Phase-1 (RED-first): this defines the ParallelLns API and guards the
// correctness invariants a parallel seed-race + adopt-best MUST preserve:
//   (a) VALIDITY  -- the adopted joint plan is collision-free (vertex+swap) on
//       a solvable instance, for T = 1, 4, 8 threads.
//   (b) CONSISTENCY -- the reported best_conf equals an INDEPENDENT recompute
//       over the returned paths (catches a merge/adopt bug that returns metadata
//       not matching the actual paths).
//   (c) MONOTONE  -- best_conf <= init_conf.
//   (d) THREAD-SAFETY -- repeated T=8 solves are ALWAYS valid; a data race on the
//       shared incumbent would intermittently corrupt a path -> conf>0 or crash.
// PERF (parallel beats single) is wall-clock-budget dependent -> flaky as a unit
// test, so it is MEASURED in the Phase-5 arena bench, not asserted here. We PRINT
// best_cost / total_iters so the speed-up is visible by eye.
#include <cassert>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include "parallel_lns.h"

namespace L = DPFork::Lacam;
using DPFork::WLns::ParallelLns;
using DPFork::WLns::Path;
using DPFork::WLns::PLnsConfig;
using DPFork::WLns::PLnsResult;
using DPFork::WLns::WeightedHeuristicOwner;
using DPFork::WLns::WorkerCostToGo;

// ---- Independent test oracle: count vertex + head-on-swap collisions over the
// window with NO dependence on WinnerLns internals, so it can catch a bug in
// them. Vertex: two agents on the same cell at the same t. Swap: i goes u->v
// while j goes v->u over the same step.
static long long joint_conflicts(const std::vector<Path>& paths, int window) {
    long long c = 0;
    const int N = static_cast<int>(paths.size());
    for (int t = 0; t <= window; ++t) {
        for (int i = 0; i < N; ++i)
            for (int j = i + 1; j < N; ++j)
                if (paths[i][t].loc == paths[j][t].loc) ++c;
        if (t < window)
            for (int i = 0; i < N; ++i)
                for (int j = i + 1; j < N; ++j)
                    if (paths[i][t].loc != paths[i][t + 1].loc &&
                        paths[i][t].loc == paths[j][t + 1].loc &&
                        paths[j][t].loc == paths[i][t + 1].loc)
                        ++c;
    }
    return c;
}

// (a)+(b)+(c): on a congested crossing (12 agents, opposite corners) every
// thread count must return a COLLISION-FREE joint plan whose reported best_conf
// matches an independent recount, and never above the init count.
static void test_parallel_validity_and_consistency() {
    for (int T : {1, 4, 8}) {
        L::Grid g = L::Grid::open(10, 10);
        L::Config starts;
        std::vector<int> goals;
        for (int i = 0; i < 12; ++i) {
            starts.push_back(L::State{i, 0});
            goals.push_back(99 - i);
        }
        std::vector<std::uint8_t> frozen(12, 0);
        PLnsConfig pcfg;
        pcfg.threads = T;
        pcfg.lns.window = 24;
        // SealedHeuristic pre-warms every goal table ONCE then serves pure const
        // reads, so the single shared cost-to-go is safe for the parallel race
        // (Grid::goal_dist writes an LRU stamp even on a cache hit -> not shareable).
        DPFork::WLns::SealedHeuristic sealed(g, goals);
        ParallelLns p(g, goals, sealed.cost_to_go(), frozen, /*seed=*/3, pcfg);
        PLnsResult r = p.solve(starts, /*budget_us=*/200000);

        const long long oracle = joint_conflicts(r.paths, pcfg.lns.window);
        assert(oracle == 0);                  // (a) valid on a solvable instance
        assert(r.best_conf == 0);             // (a) and the planner agrees
        assert(r.best_conf == oracle);        // (b) reported == independent recount
        assert(r.best_conf <= r.init_conf);   // (c) monotone
        assert(r.threads == T);
        std::printf(
            "  T=%d: valid conf=0 (oracle ok), init_conf=%lld best_cost=%lld "
            "total_iters=%lld winner=%d: OK\n",
            T, r.init_conf, r.best_cost, r.total_iters, r.winner);
    }
}

// (d): hammer T=8 repeatedly with different seeds; a race in the shared
// incumbent / merge would intermittently corrupt a returned path.
static void test_thread_safety_repeated() {
    for (int rep = 0; rep < 6; ++rep) {
        L::Grid g = L::Grid::open(10, 10);
        L::Config starts;
        std::vector<int> goals;
        for (int i = 0; i < 12; ++i) {
            starts.push_back(L::State{i, 0});
            goals.push_back(99 - i);
        }
        std::vector<std::uint8_t> frozen(12, 0);
        PLnsConfig pcfg;
        pcfg.threads = 8;
        pcfg.lns.window = 24;
        DPFork::WLns::SealedHeuristic sealed(g, goals);
        ParallelLns p(g, goals, sealed.cost_to_go(), frozen,
                      /*seed=*/static_cast<std::uint32_t>(7 + rep), pcfg);
        PLnsResult r = p.solve(starts, /*budget_us=*/120000);
        assert(joint_conflicts(r.paths, pcfg.lns.window) == 0);
        assert(r.best_conf == 0);
    }
    std::printf("  thread-safety: 6x T=8 solves all collision-free: OK\n");
}

// adopt-best returns a REAL, self-consistent member: a lone agent must arrive at
// its goal as-soon-as-possible and rest (the cost-optimal plan), and the result
// is collision-free -- i.e. the raced winner is a valid full solution, not stale
// metadata.
static void test_adopt_best_selfconsistent() {
    L::Grid g = L::Grid::open(8, 8);
    L::Config starts = {L::State{0, 0}};
    std::vector<int> goals = {7};
    std::vector<std::uint8_t> frozen = {0};
    PLnsConfig pcfg;
    pcfg.threads = 4;
    pcfg.lns.window = 20;
    DPFork::WLns::SealedHeuristic sealed(g, goals);
    ParallelLns p(g, goals, sealed.cost_to_go(), frozen, /*seed=*/1, pcfg);
    PLnsResult r = p.solve(starts, /*budget_us=*/20000);

    int arrive = -1;
    for (int t = 0; t <= pcfg.lns.window; ++t)
        if (r.paths[0][t].loc == 7) {
            arrive = t;
            break;
        }
    assert(arrive >= 0 && arrive <= 8);  // arrives ~asap (7 forward, already east)
    for (int t = arrive; t <= pcfg.lns.window; ++t)
        assert(r.paths[0][t].loc == 7);  // and rests
    assert(joint_conflicts(r.paths, pcfg.lns.window) == 0);
    std::printf("  adopt-best: lone agent arrives t=%d & rests, self-consistent: OK\n",
                arrive);
}

// SealedHeuristic(grid, goals, source) must freeze an ARBITRARY cost-to-go (the
// gate seals the highway WeightedDist this way) and serve reads that match the
// source exactly; an unsealed goal returns -1.
static void test_sealed_arbitrary_source() {
    L::Grid g = L::Grid::open(5, 5);
    std::vector<int> goals = {0, 24};
    L::CostToGo src = [](int goal, int loc, int ori) {
        return goal * 1000 + loc * 4 + ori;  // recognizable, ori-dependent
    };
    DPFork::WLns::SealedHeuristic sealed(g, goals, src);
    auto h = sealed.cost_to_go();
    for (int goal : goals)
        for (int loc = 0; loc < g.cells(); ++loc)
            for (int ori = 0; ori < 4; ++ori)
                assert(h(goal, loc, ori) == src(goal, loc, ori));
    assert(h(/*unsealed goal=*/12, 0, 0) == -1);
    std::printf("  sealed(arbitrary source): reads match source, unsealed->-1: OK\n");
}

// The production gate must not share lazy mutable heuristic caches between
// workers. A factory constructor gives each worker private ownership; this test
// asserts the factory is called once per worker and the solve remains valid.
static void test_worker_private_heuristic_factory() {
    L::Grid g = L::Grid::open(6, 6);
    L::Config starts = {
        L::State{0, 0}, L::State{1, 0}, L::State{6, 0}, L::State{7, 0},
    };
    std::vector<int> goals = {35, 34, 29, 28};
    std::vector<std::uint8_t> frozen(starts.size(), 0);
    PLnsConfig pcfg;
    pcfg.threads = 4;
    pcfg.lns.window = 16;
    std::atomic<int> factory_calls{0};
    ParallelLns p(
        g, goals,
        [&](int /*worker*/) {
            ++factory_calls;
            auto owner = std::make_shared<L::Grid>(g);
            return WorkerCostToGo{owner->make_self_heuristic(), owner};
        },
        frozen, /*seed=*/11, pcfg);
    PLnsResult r = p.solve(starts, /*budget_us=*/80000);
    assert(factory_calls.load() == pcfg.threads);
    assert(joint_conflicts(r.paths, pcfg.lns.window) == 0);
    std::printf("  heuristic factory: %d private workers, valid: OK\n",
                factory_calls.load());
}

// budget_us<=0 must not call WinnerLns::improve(), whose loop is intentionally
// time-gated only for positive budgets. The race should return the initialized
// incumbent immediately.
static void test_zero_budget_returns_init() {
    L::Grid g = L::Grid::open(5, 5);
    L::Config starts = {L::State{0, 0}, L::State{4, 2}};
    std::vector<int> goals = {24, 20};
    std::vector<std::uint8_t> frozen(2, 0);
    PLnsConfig pcfg;
    pcfg.threads = 3;
    pcfg.lns.window = 8;
    DPFork::WLns::SealedHeuristic sealed(g, goals);
    ParallelLns p(g, goals, sealed.cost_to_go(), frozen, /*seed=*/19, pcfg);
    PLnsResult r = p.solve(starts, /*budget_us=*/0);
    assert(r.threads == pcfg.threads);
    assert(static_cast<int>(r.paths.size()) == static_cast<int>(starts.size()));
    assert(static_cast<int>(r.paths[0].size()) == pcfg.lns.window + 1);
    std::printf("  zero-budget: returns initialized incumbent: OK\n");
}

static void test_solve_from_forwards_replan_set() {
    L::Grid g = L::Grid::open(1, 5);
    L::Config starts = {L::State{0, 0}};
    std::vector<int> goals = {4};
    std::vector<std::uint8_t> frozen = {0};
    PLnsConfig pcfg;
    pcfg.threads = 3;
    pcfg.lns.window = 6;

    Path wait(static_cast<std::size_t>(pcfg.lns.window + 1), starts[0]);
    std::vector<Path> seed = {wait};
    DPFork::WLns::SealedHeuristic sealed(g, goals);
    ParallelLns p(g, goals, sealed.cost_to_go(), frozen, /*seed=*/29, pcfg);

    PLnsResult kept = p.solve_from(seed, {}, /*budget_us=*/0);
    for (const L::State& s : kept.paths[0]) assert(s.loc == 0);

    PLnsResult repaired = p.solve_from(seed, {0}, /*budget_us=*/0);
    bool moved = false;
    for (const L::State& s : repaired.paths[0]) moved = moved || s.loc != 0;
    assert(moved);
    assert(repaired.paths[0].back().loc == 4);
    std::printf("  solve_from replan: worker reroutes requested agents: OK\n");
}

static void test_sealed_cell_heuristic() {
    L::Grid g = L::Grid::open(3, 3);
    std::vector<int> goals = {8};
    DPFork::WLns::SealedCellHeuristic uniform(
        g, goals, L::make_uniform_weights(g));
    L::CostToGo h0 = uniform.cost_to_go();
    assert(h0(8, 8, 0) == 0);
    assert(h0(8, 0, 0) == 4);
    assert(h0(8, 0, 2) == 4);  // cell-level table is orientation-independent

    DPFork::WLns::SealedCellHeuristic highway(
        g, goals, L::make_highway_weights(g, 5));
    L::CostToGo hw = highway.cost_to_go();
    assert(hw(8, 0, 0) >= h0(8, 0, 0));
    assert(hw(8, 8, 3) == 0);
    std::printf("  sealed-cell heuristic: uniform/highway read-only tables: OK\n");
}

// WeightedHeuristicOwner is the production PLNS factory payload: it owns both a
// private Grid copy and the mutable WeightedDist cache, because WeightedDist
// stores a Grid reference. The type-erased owner must keep that reference valid
// for as long as the CostToGo functor is used by the worker.
static void test_weighted_owner_lifetime() {
    L::Grid g = L::Grid::open(3, 3);
    std::shared_ptr<WeightedHeuristicOwner> owner =
        std::make_shared<WeightedHeuristicOwner>(g, L::make_uniform_weights(g));
    WorkerCostToGo wh{owner->cost_to_go(), owner};
    owner.reset();
    assert(wh.h(8, 8, 0) == 0);
    assert(wh.h(8, 0, 0) == 4);
    std::printf("  weighted-owner lifetime: cost-to-go remains valid: OK\n");
}

static void test_worker_settings_forwarded() {
    L::Grid g = L::Grid::open(6, 6);
    L::Config starts = {L::State{0, 0}, L::State{1, 0}, L::State{6, 0}};
    std::vector<int> goals = {35, 34, 29};
    std::vector<std::uint8_t> frozen(starts.size(), 0);
    PLnsConfig pcfg;
    pcfg.threads = 3;
    pcfg.lns.window = 14;
    DPFork::WLns::SealedHeuristic sealed(g, goals);
    L::CostToGo base_h = sealed.cost_to_go();
    ParallelLns p(g, goals, base_h, frozen, /*seed=*/23, pcfg);
    std::atomic<int> gp_calls{0};
    std::atomic<int> cw_calls{0};
    p.set_agent_heuristic([&](int a, int loc, int ori) -> int {
        ++gp_calls;
        return base_h(goals[static_cast<std::size_t>(a)], loc, ori);
    });
    p.set_congestion([&](int /*from*/, int /*dir*/, int /*to*/) -> long long {
        ++cw_calls;
        return 0;
    });
    PLnsResult r = p.solve(starts, /*budget_us=*/50000);
    assert(joint_conflicts(r.paths, pcfg.lns.window) == 0);
    assert(gp_calls.load() > 0);
    assert(cw_calls.load() > 0);
    std::printf("  worker settings: gp/congestion forwarded to workers: OK\n");
}

// Pool reuse: two consecutive solves on the SAME grid+threads must BOTH return
// collision-free, self-consistent plans. The 1st call allocates the persistent
// worker pool; the 2nd REUSES it via reset_problem (the new per-tick path that
// avoids re-allocating each worker's O(cells*window) PathTable). A stale buffer
// or a missed reset would corrupt the 2nd plan -> conf>0 or a metadata mismatch.
static void test_pool_reuse_across_solves() {
    L::Grid g = L::Grid::open(8, 8);
    L::Config starts;
    std::vector<int> goals;
    for (int i = 0; i < 10; ++i) {
        starts.push_back(L::State{i, 0});
        goals.push_back(63 - i);
    }
    std::vector<std::uint8_t> frozen(starts.size(), 0);
    PLnsConfig pcfg;
    pcfg.threads = 4;
    pcfg.lns.window = 16;
    DPFork::WLns::SealedHeuristic sealed(g, goals);
    for (int pass = 0; pass < 2; ++pass) {
        ParallelLns p(g, goals, sealed.cost_to_go(), frozen, /*seed=*/7, pcfg);
        PLnsResult r = p.solve(starts, /*budget_us=*/80000);
        assert(joint_conflicts(r.paths, pcfg.lns.window) == 0);
        assert(r.best_conf == joint_conflicts(r.paths, pcfg.lns.window));
    }
    std::printf("  pool reuse: 2nd solve reuses workers, plan still valid: OK\n");
}

int main() {
    test_parallel_validity_and_consistency();
    test_pool_reuse_across_solves();
    test_thread_safety_repeated();
    test_adopt_best_selfconsistent();
    test_worker_private_heuristic_factory();
    test_zero_budget_returns_init();
    test_solve_from_forwards_replan_set();
    test_sealed_cell_heuristic();
    test_weighted_owner_lifetime();
    test_worker_settings_forwarded();
    test_sealed_arbitrary_source();
    std::printf("parallel_lns (winner seed-race + adopt-best): all OK\n");
    return 0;
}
