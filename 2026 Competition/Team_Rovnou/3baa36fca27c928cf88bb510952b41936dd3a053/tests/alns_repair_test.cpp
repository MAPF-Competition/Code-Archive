#include <cassert>
#include <cstdio>
#include <vector>

#include "winner_lns.h"

namespace L = DPFork::Lacam;
using DPFork::WLns::Path;
using DPFork::WLns::WinnerLns;
using DPFork::WLns::WLnsConfig;

static Path padded_path(std::initializer_list<L::State> prefix, int window) {
    Path p(prefix);
    while (static_cast<int>(p.size()) <= window) p.push_back(p.back());
    return p;
}

// A2 vertical slice: the PP repair mode must remove a conflicting neighbourhood
// and reinsert agents one-by-one against a hard reservation table. The old soft
// repair could leave a bad path in the batch; the PP gate only accepts conf=0.
static void test_pp_repair_accepts_only_collision_free_solution() {
    L::Grid g = L::Grid::open(3, 3);
    WLnsConfig cfg;
    cfg.window = 6;
    cfg.neighbor = 2;
    cfg.pp_repair = true;

    std::vector<int> goals = {5, 3};
    std::vector<std::uint8_t> frozen(2, 0);
    WinnerLns lns(g, goals, g.make_self_heuristic(), frozen, 17, cfg);

    std::vector<Path> seed;
    seed.push_back(padded_path({L::State{3, 0}, L::State{4, 0}, L::State{5, 0}},
                               cfg.window));
    seed.push_back(padded_path({L::State{5, 2}, L::State{4, 2}, L::State{3, 2}},
                               cfg.window));
    lns.init_from(seed, {});
    assert(lns.conflicts() > 0);

    auto result = lns.improve(120000);
    assert(result.pp_repairs > 0);
    assert(result.best_conf == 0);
    assert(lns.conflicts() == 0);
    std::printf("  pp repair: conf %lld->%lld pp=%lld fail=%lld: OK\n",
                result.init_conf, result.best_conf, result.pp_repairs,
                result.pp_failures);
}

int main() {
    test_pp_repair_accepts_only_collision_free_solution();
    std::printf("alns_repair: all OK\n");
    return 0;
}
