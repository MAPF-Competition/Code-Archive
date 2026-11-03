// rovnou increment-1 test suite: config / grid / oracle / iterative PIBT.
// Standalone (stdlib only), asserts live via -UNDEBUG.
#include <cassert>
#include <cstdlib>
#include <string>
#include <vector>

#include "../core/config.h"
#include "../core/episode_config.h"
#include "../core/grid.h"
#include "../core/oracle.h"
#include "../core/pibt.h"

using namespace rovnou;

static const char* kMap5 =
    "type octile\nheight 5\nwidth 5\nmap\n"
    ".....\n"
    ".@@@.\n"
    ".....\n"
    ".@.@.\n"
    ".....\n";

static void test_config() {
    setenv("ROVNOU_PIBT_WORK", "1234", 1);
    setenv("ROVNOU_ORACLE_THREADS", "3", 1);
    Config c = Config::from_env();
    assert(c.pibt_work_limit == 1234 && c.oracle_threads == 3);
    // FROZEN: later env mutation must not affect an existing instance.
    setenv("ROVNOU_PIBT_WORK", "9", 1);
    assert(c.pibt_work_limit == 1234);
    unsetenv("ROVNOU_PIBT_WORK");
    unsetenv("ROVNOU_ORACLE_THREADS");
    Config d = Config::from_env();
    assert(d.pibt_work_limit == 4000 && d.oracle_threads == 4);  // defaults
    assert(Config::parse_ll("xyz", 7) == 7);
}

static void test_episode_config_v2_knobs() {
    setenv("LORR_ROVNOU_ORI_H", "on", 1);
    setenv("LORR_ROVNOU_DEADLINE", "on", 1);
    setenv("LORR_ROVNOU_FLOW_THREADS", "9", 1);
    setenv("LORR_ROVNOU_DEADLINE_UNITS_PER_MS", "5000", 1);
    setenv("LORR_ROVNOU_FLOW_BATCH", "128", 1);
    EpisodeConfigInput input;
    input.num_agents = 10;
    const EpisodeConfig c = EpisodeConfig::resolve(input);
    assert(c.enable_ori_h);
    assert(c.enable_deadline);
    assert(c.flow_threads == 9);
    assert(c.deadline_units_per_ms == 5000);
    assert(c.flow_batch == 128);
    unsetenv("LORR_ROVNOU_ORI_H");
    unsetenv("LORR_ROVNOU_DEADLINE");
    unsetenv("LORR_ROVNOU_FLOW_THREADS");
    unsetenv("LORR_ROVNOU_DEADLINE_UNITS_PER_MS");
    unsetenv("LORR_ROVNOU_FLOW_BATCH");
    const EpisodeConfig d = EpisodeConfig::resolve(input);
    assert(!d.enable_ori_h);
    assert(!d.enable_deadline);
    assert(d.flow_threads == 1);
    assert(d.deadline_units_per_ms == 20000);
    assert(d.flow_batch == 0);  // OFF == the Jacobi sweep
}

static void test_grid() {
    Grid g;
    assert(Grid::parse(kMap5, g));
    assert(g.rows == 5 && g.cols == 5);
    assert(g.walkable_count() == 25 - 3 - 2);
    assert(g.walkable(g.at(0, 0)) && !g.walkable(g.at(1, 1)));
    Cell nb[4];
    assert(g.neighbors(g.at(0, 0), nb) == 2);       // E + S
    assert(g.neighbors(g.at(2, 2), nb) == 3);       // E,W + S(3,2)
    assert(g.neighbors(g.at(0, 2), nb) == 2);       // E,W (S is wall)
}

static void test_oracle() {
    Grid g;
    assert(Grid::parse(kMap5, g));
    Oracle o;
    o.build(g, 2);
    assert(o.ready() && o.walkable() == 20);
    // straight line on the open top row
    assert(o.dist(g.at(0, 0), g.at(0, 4)) == 4);
    // detour around the wall row: (0,2) -> (2,2) must go around @@@:
    // manhattan 2, true = 2? (1,2) is wall -> path 0,2->0,3?? no: row1 cols1-3
    // are walls, so go via col 0 or col 4: (0,2)->(0,0)? shortest via col4:
    // (0,2)->(0,4)->(2,4)->(2,2) = 2+2+2 = 6, via col0 same = 6.
    assert(o.dist(g.at(0, 2), g.at(2, 2)) == 6);
    // symmetry + self + wall
    assert(o.dist(g.at(2, 2), g.at(0, 2)) == 6);
    assert(o.dist(g.at(0, 0), g.at(0, 0)) == 0);
    assert(o.dist(g.at(1, 1), g.at(0, 0)) == -1);
    // uint64 triangle indexing sane at orz scale
    const std::uint64_t W = 96603;
    assert(Oracle::tri_idx(W - 1, W - 1) == W * (W + 1) / 2 - 1);
    assert(Oracle::tri_idx(W - 1, W - 1) > 0xFFFFFFFFull);
}

// PIBT harness: run one step on kMap5-like open 1x5 corridor grids.
static void test_pibt_headon_no_swap() {
    // 1x5 open corridor; agents at ends moving toward each other.
    Grid g;
    assert(Grid::parse("type o\nheight 1\nwidth 5\nmap\n.....\n", g));
    std::vector<Cell> pos = {0, 4};
    std::vector<Cell> goal = {4, 0};
    auto nb = [&](Cell c, Cell out[4]) { return g.neighbors(c, out); };
    auto h = [&](AgentId a, Cell c) {
        int d = std::abs(goal[static_cast<size_t>(a)] % 5 - c % 5);
        return d;
    };
    std::vector<AgentId> order = {0, 1};
    for (int t = 0; t < 3; ++t) {
        auto r = Pibt::step(g.cells(), nb, pos, order, h, 1000);
        // invariants: distinct cells, no swap
        assert(r.next[0] != r.next[1]);
        assert(!(r.next[0] == pos[1] && r.next[1] == pos[0]));
        pos = r.next;
    }
    // agent 0 (higher priority) must have made progress toward col 4
    assert(pos[0] % 5 >= 2);
}

static void test_pibt_chain_push() {
    // 1x4 corridor, agents at 0,1,2; leader (highest prio) at 0 wants col 3.
    Grid g;
    assert(Grid::parse("type o\nheight 1\nwidth 4\nmap\n....\n", g));
    std::vector<Cell> pos = {0, 1, 2};
    auto nb = [&](Cell c, Cell out[4]) { return g.neighbors(c, out); };
    auto h = [&](AgentId a, Cell c) {
        return a == 0 ? 3 - (c % 4) : 0;  // followers indifferent (h flat)
    };
    std::vector<AgentId> order = {0, 1, 2};
    auto r = Pibt::step(g.cells(), nb, pos, order, h, 1000);
    // leader advances; whole train shifts (1->2, 2->3) via push
    assert(r.next[0] == 1 && r.next[1] == 2 && r.next[2] == 3);
}

static void test_pibt_work_bound_safety() {
    // zero work budget: everyone must safely stay (no crash, no conflicts).
    Grid g;
    assert(Grid::parse("type o\nheight 1\nwidth 4\nmap\n....\n", g));
    std::vector<Cell> pos = {0, 1, 2};
    auto nb = [&](Cell c, Cell out[4]) { return g.neighbors(c, out); };
    auto h = [&](AgentId, Cell c) { return c % 4; };
    std::vector<AgentId> order = {0, 1, 2};
    auto r = Pibt::step(g.cells(), nb, pos, order, h, 1);
    assert(r.next[0] != r.next[1] && r.next[1] != r.next[2] &&
           r.next[0] != r.next[2]);
}

static void test_pibt_determinism() {
    Grid g;
    assert(Grid::parse(kMap5, g));
    Oracle o; o.build(g, 1);
    std::vector<Cell> pos = {g.at(0, 0), g.at(0, 4), g.at(4, 0), g.at(4, 4)};
    std::vector<Cell> goal = {g.at(4, 4), g.at(4, 0), g.at(0, 4), g.at(0, 0)};
    auto nb = [&](Cell c, Cell out[4]) { return g.neighbors(c, out); };
    auto h = [&](AgentId a, Cell c) {
        int d = o.dist(c, goal[static_cast<size_t>(a)]);
        return d < 0 ? 1 << 20 : d;
    };
    std::vector<AgentId> order = {0, 1, 2, 3};
    auto r1 = Pibt::step(g.cells(), nb, pos, order, h, 1000);
    auto r2 = Pibt::step(g.cells(), nb, pos, order, h, 1000);
    assert(r1.next == r2.next);
}

int main() {
    test_config();
    test_episode_config_v2_knobs();
    test_grid();
    test_oracle();
    test_pibt_headon_no_swap();
    test_pibt_chain_push();
    test_pibt_work_bound_safety();
    test_pibt_determinism();
    return 0;
}
