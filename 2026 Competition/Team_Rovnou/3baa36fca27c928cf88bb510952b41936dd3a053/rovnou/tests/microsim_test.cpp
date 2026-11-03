// rovnou integration test: MicroSim end-to-end — N agents complete errand
// chains on a walled grid with ZERO safety violations (microsim asserts vertex
// + swap every tick) and full determinism across reruns.
#include <cassert>
#include <deque>
#include <string>
#include <vector>

#include "../core/grid.h"
#include "../core/oracle.h"
#include "../sim/microsim.h"

using namespace rovnou;

static const char* kMap10 =
    "type octile\nheight 10\nwidth 10\nmap\n"
    "..........\n"
    ".@@@.@@@..\n"
    ".@.......\n"  // note: row padded below if short
    "..........\n"
    ".@@@.@@@..\n"
    "..........\n"
    ".@.@.@.@..\n"
    "..........\n"
    ".@@@@@@@..\n"
    "..........\n";

static long long run_once() {
    Grid g;
    assert(Grid::parse(kMap10, g));
    Oracle o;
    o.build(g, 2);

    std::vector<Cell> starts;
    for (int c = 0; c < 8; ++c) starts.push_back(g.at(0, c));

    // 20 tasks, each a 2-errand chain across the map (all on walkable cells).
    std::deque<std::deque<Cell>> pool;
    const int pickups_r[4] = {3, 5, 7, 9};
    for (int i = 0; i < 20; ++i) {
        const int r1 = pickups_r[i % 4], c1 = (i * 3) % 10;
        const int r2 = pickups_r[(i + 2) % 4], c2 = (i * 7 + 4) % 10;
        std::deque<Cell> t;
        Cell a = g.at(r1, c1), b = g.at(r2, c2);
        if (!g.walkable(a)) a = g.at(r1, 0);
        if (!g.walkable(b)) b = g.at(r2, 0);
        t.push_back(a); t.push_back(b);
        pool.push_back(t);
    }

    MicroSim sim(g, o, starts, pool, /*work_limit=*/4000);
    for (int t = 0; t < 600 && sim.completed_tasks < 20; ++t) sim.tick();
    return sim.completed_tasks * 1000 + sim.completed_errands;
}

int main() {
    const long long r1 = run_once();
    // all 20 tasks (40 errands) complete within the horizon
    assert(r1 == 20 * 1000 + 40);
    // determinism: identical rerun
    const long long r2 = run_once();
    assert(r1 == r2);
    return 0;
}
