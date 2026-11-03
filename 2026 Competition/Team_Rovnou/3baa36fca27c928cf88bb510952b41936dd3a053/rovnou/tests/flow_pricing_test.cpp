// rovnou mid-layer test: live counter-flow field tallies each agent's intended
// step and reports the opposing flow into an edge.
#include <cassert>
#include <vector>

#include "../core/grid.h"
#include "../fast/goal_heuristic.h"
#include "../mid/flow_pricing.h"

using namespace rovnou;

int main() {
    Grid g;
    assert(Grid::parse(
        "type octile\nheight 5\nwidth 5\nmap\n"
        ".....\n.....\n.....\n.....\n.....\n",
        g));
    GoalHeuristic heur(g);

    // Agent 0 heads East across row 2; agent 1 heads West (head-on).
    std::vector<Cell> pos = {g.at(2, 0), g.at(2, 4)};
    std::vector<Cell> goal = {g.at(2, 4), g.at(2, 0)};
    std::vector<char> active = {1, 1};

    const FlowField f = FlowPricer::build(g, heur, pos, goal, active);

    // Intended directions: agent0 East (dir 0) from (2,0); agent1 West (dir 2).
    assert(f.out[(static_cast<size_t>(g.at(2, 0)) << 2) | 0] == 1);
    assert(f.out[(static_cast<size_t>(g.at(2, 4)) << 2) | 2] == 1);

    // Counter-flow into (2,4) when moving East = agents at (2,4) heading West.
    assert(f.counter(g.at(2, 4), /*d=E*/ 0) == 1);
    // Counter-flow into (2,0) when moving West = agents at (2,0) heading East.
    assert(f.counter(g.at(2, 0), /*d=W*/ 2) == 1);
    // No counter-flow on an orthogonal move.
    assert(f.counter(g.at(2, 2), /*d=S*/ 1) == 0);

    // Parked agents are excluded.
    {
        std::vector<char> parked = {1, 0};
        const FlowField fp = FlowPricer::build(g, heur, pos, goal, parked);
        assert(fp.out[(static_cast<size_t>(g.at(2, 4)) << 2) | 2] == 0);
    }

    // Determinism.
    const FlowField f2 = FlowPricer::build(g, heur, pos, goal, active);
    assert(f.out == f2.out);

    // Stage 2: congestion in the DISTANCE FIELD makes the heuristic REROUTE.
    // Two parallel corridors joined at the ends (a loop); the DIRECT top route
    // is jammed with counter-flow, so the congestion-aware Dijkstra takes the
    // longer clean bottom route.
    {
        Grid loop;
        assert(Grid::parse(
            "type octile\nheight 3\nwidth 5\nmap\n.....\n.@@@.\n.....\n", loop));
        GoalHeuristic h(loop);
        const Cell start = loop.at(0, 0);
        const Cell dst = loop.at(0, 4);
        assert(h.distance(start, dst) == 4);  // BFS: straight across the top

        // Heavy West-heading flow on the top-corridor heads -> eastbound moves
        // into them are congested.
        FlowField cflow;
        cflow.out.assign(static_cast<size_t>(loop.cells()) * 4, 0);
        for (int c = 1; c <= 4; ++c)
            cflow.out[(static_cast<size_t>(loop.at(0, c)) << 2) | 2] = 5;

        h.begin_cycle(&cflow, /*lambda=*/10);
        const std::vector<Cell> targets = {dst, dst, loop.at(2, 4)};
        const std::vector<char> target_active = {1, 1, 0};
        const GoalHeuristic::PrewarmStats prewarm =
            h.prewarm_targets(targets, target_active, /*threads=*/2,
                              /*oriented=*/false);
        assert(prewarm.requested == 2);
        assert(prewarm.unique == 1);
        assert(prewarm.built == 1);
        assert(prewarm.cached == 0);
        assert(prewarm.threads == 2);

        const GoalHeuristic::PrewarmStats cached =
            h.prewarm_targets(targets, target_active, /*threads=*/2,
                              /*oriented=*/false);
        assert(cached.requested == 2);
        assert(cached.unique == 1);
        assert(cached.built == 0);
        assert(cached.cached == 1);

        // Clean bottom loop is 8 edges; the jammed top is 4*(1+10*5)=204.
        assert(h.distance(start, dst) == 8);
        h.end_cycle();
        assert(h.distance(start, dst) == 4);  // reverts to the base field
    }

    return 0;
}
