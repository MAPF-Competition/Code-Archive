// Unit test for COOPERATIVE parallel LNS (src/dp_fork/coop_lns.h).
// Guards the invariants the shared-incumbent + gossip race MUST preserve:
//   (a) VALIDITY    -- the adopted joint plan is collision-free (vertex+swap), for
//                      T = 1, 4 threads, on a congested crossing.
//   (b) CONSISTENCY -- reported best_conf == an INDEPENDENT recount over the paths.
//   (c) MONOTONE    -- best_cost <= init_cost (cooperation never worsens the seed).
//   (d) COOPERATES  -- on a congestible instance with budget, the incumbent is
//                      actually improved (total_pushes >= 1, total_iters > 0).
//   (e) THREAD-SAFE -- repeated T=4 runs are ALWAYS valid (a race on the shared
//                      incumbent would intermittently corrupt a path -> conf>0).
// Throughput/scaling is wall-clock dependent -> MEASURED in the arena/bench, not
// asserted; we PRINT iters/syncs/pushes so cooperation is visible by eye.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "coop_lns.h"
#include "parallel_lns.h"  // SealedHeuristic (read-only cost-to-go for the workers)

namespace L = DPFork::Lacam;
using DPFork::WLns::CoopLns;
using DPFork::WLns::CoopResult;
using DPFork::WLns::Path;
using DPFork::WLns::WLnsConfig;

// Independent oracle: vertex + head-on-swap collisions over the window, with NO
// dependence on WinnerLns/CoopLns internals.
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

static void test_coop_valid_consistent_cooperates() {
    for (int T : {1, 4}) {
        L::Grid g = L::Grid::open(10, 10);
        L::Config starts;
        std::vector<int> goals;
        for (int i = 0; i < 12; ++i) {
            starts.push_back(L::State{i, 0});
            goals.push_back(99 - i);  // opposite corner -> congested crossing
        }
        std::vector<std::uint8_t> frozen(12, 0);
        WLnsConfig cfg;
        cfg.window = 24;
        DPFork::WLns::SealedHeuristic sealed(g, goals);
        CoopLns coop(g, goals, sealed.cost_to_go(), frozen, /*seed=*/5, T, cfg,
                     /*sync_us=*/5000);
        CoopResult r = coop.solve(starts, /*budget_us=*/200000);

        const long long recount = joint_conflicts(r.paths, cfg.window);
        assert(recount == 0);                 // (a) valid
        assert(r.best_conf == recount);       // (b) consistent
        assert(r.best_cost <= r.init_cost);   // (c) monotone
        assert(r.total_iters > 0);            // (d) workers ran
        assert(r.total_pushes >= 1);          // (d) the incumbent was improved
        std::printf(
            "  coop T=%d: conf=0 consistent, iters=%lld syncs=%lld pushes=%lld "
            "cost=%lld->%lld: OK\n",
            T, r.total_iters, r.total_syncs, r.total_pushes, r.init_cost,
            r.best_cost);
    }
}

static void test_coop_thread_safe_repeated() {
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
    DPFork::WLns::SealedHeuristic sealed(g, goals);
    for (int rep = 0; rep < 6; ++rep) {
        CoopLns coop(g, goals, sealed.cost_to_go(), frozen,
                     /*seed=*/static_cast<std::uint32_t>(100 + rep), 4, cfg,
                     /*sync_us=*/3000);
        CoopResult r = coop.solve(starts, /*budget_us=*/60000);
        assert(joint_conflicts(r.paths, cfg.window) == 0);
    }
    std::printf("  coop thread-safety: 6x T=4 runs all collision-free: OK\n");
}

static void test_coop_solve_from_forwards_replan_set() {
    L::Grid g = L::Grid::open(1, 5);
    L::Config starts = {L::State{0, 0}};
    std::vector<int> goals = {4};
    std::vector<std::uint8_t> frozen = {0};
    WLnsConfig cfg;
    cfg.window = 6;
    Path wait(static_cast<std::size_t>(cfg.window + 1), starts[0]);
    std::vector<Path> seed = {wait};
    DPFork::WLns::SealedHeuristic sealed(g, goals);
    CoopLns coop(g, goals, sealed.cost_to_go(), frozen, /*seed=*/17,
                 /*threads=*/2, cfg, /*sync_us=*/3000);

    CoopResult kept = coop.solve_from(seed, {}, /*budget_us=*/0);
    for (const L::State& s : kept.paths[0]) assert(s.loc == 0);

    CoopResult repaired = coop.solve_from(seed, {0}, /*budget_us=*/0);
    bool moved = false;
    for (const L::State& s : repaired.paths[0]) moved = moved || s.loc != 0;
    assert(moved);
    assert(repaired.paths[0].back().loc == 4);
    std::printf("  coop solve_from replan: shared seed reroutes requested agents: OK\n");
}

int main() {
    test_coop_valid_consistent_cooperates();
    test_coop_thread_safe_repeated();
    test_coop_solve_from_forwards_replan_set();
    std::printf("coop_lns (shared incumbent + gossip): all OK\n");
    return 0;
}
