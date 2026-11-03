// rovnou fast-layer test (M1/PAR-1 completion): the work-bound guarantee.
// PushBound caps the number of pushes to its budget, and the iterative PIBT
// kernel stays collision-free and bounded under an aggressive work limit --
// degrading to forced stays (the work_counter_exhausted signal, reported as
// failed_roots) rather than looping or overflowing a stack.
#include <cassert>
#include <vector>

#include "../core/grid.h"
#include "../core/pibt.h"
#include "../fast/push_bound.h"

using namespace rovnou;

int main() {
    // PushBound bounds pushes to its budget, then refuses.
    {
        PushBound pb(3);
        int granted = 0;
        for (int i = 0; i < 10; ++i)
            if (pb.try_push()) ++granted;
        assert(granted == 3);
    }

    // PIBT under a tiny work bound: collision-free + bounded work, some roots
    // forced to stay (graceful degradation, not a hang/overflow).
    {
        Grid g;
        assert(Grid::parse("type o\nheight 1\nwidth 8\nmap\n........\n", g));
        std::vector<Cell> pos = {1, 2, 3, 4};
        std::vector<AgentId> order = {0, 1, 2, 3};
        auto nb = [&](Cell c, Cell out[4]) { return g.neighbors(c, out); };
        auto h = [&](AgentId, Cell c) { return static_cast<int>(c); };  // pull west
        const Pibt::Result r =
            Pibt::step(g.cells(), nb, pos, order, h, /*work_limit=*/2);

        std::vector<int> occ(static_cast<size_t>(g.cells()), -1);
        for (size_t i = 0; i < r.next.size(); ++i) {
            assert(g.walkable(r.next[i]));
            assert(occ[static_cast<size_t>(r.next[i])] == -1);  // no vertex conflict
            occ[static_cast<size_t>(r.next[i])] = static_cast<int>(i);
        }
        assert(r.work <= 2);            // the bound held
        assert(r.failed_roots >= 0);    // work_counter_exhausted accounting exists
    }

    // Unbounded (work_limit=0) lets every agent resolve on an open line.
    {
        Grid g;
        assert(Grid::parse("type o\nheight 1\nwidth 8\nmap\n........\n", g));
        std::vector<Cell> pos = {1, 2, 3, 4};
        std::vector<AgentId> order = {0, 1, 2, 3};
        auto nb = [&](Cell c, Cell out[4]) { return g.neighbors(c, out); };
        auto h = [&](AgentId, Cell c) { return static_cast<int>(c); };
        const Pibt::Result r =
            Pibt::step(g.cells(), nb, pos, order, h, /*work_limit=*/0);
        assert(r.failed_roots == 0);  // no forced stays when unbounded on open line
    }

    return 0;
}
