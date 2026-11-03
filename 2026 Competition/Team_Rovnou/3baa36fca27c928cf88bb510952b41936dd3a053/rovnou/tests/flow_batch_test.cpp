// rovnou mid-layer test (C-1b-GS): the counter-flow field is tallied in
// deterministic BATCHES, each batch reading the congestion the earlier batches
// deposited.
//
// The one-shot form tallies every agent's intended step against the SAME zero
// snapshot -- a Jacobi sweep. Every agent then reroutes around a jam that no
// one has entered yet, which on a corridor map produces the synchronised
// over-correction that left warehouse with zero completions for 600 ticks.
// Gauss-Seidel ordering (batch k prices against batches 0..k-1) removes it.
//
// The invariant that keeps this honest: ONE batch must reproduce the one-shot
// field byte for byte, because an empty field prices nothing.
#include <cassert>
#include <vector>

#include "../core/grid.h"
#include "../fast/goal_heuristic.h"
#include "../mid/flow_pricing.h"

using namespace rovnou;

namespace {

Grid open5() {
    Grid g;
    assert(Grid::parse("type octile\nheight 5\nwidth 5\nmap\n"
                       ".....\n.....\n.....\n.....\n.....\n",
                       g));
    return g;
}

std::size_t slot(Cell c, int dir) {
    return (static_cast<std::size_t>(c) << 2) | static_cast<std::size_t>(dir);
}

// A single batch sees an empty field, so it must tally exactly what the
// one-shot build tallies -- for any lambda.
void one_batch_is_the_one_shot_field() {
    const Grid g = open5();
    GoalHeuristic heur(g);
    const std::vector<Cell> pos = {g.at(2, 0), g.at(2, 4), g.at(0, 2)};
    const std::vector<Cell> goal = {g.at(2, 4), g.at(2, 0), g.at(4, 2)};
    const std::vector<char> active = {1, 1, 1};

    const FlowField jacobi = FlowPricer::build(g, heur, pos, goal, active);
    for (int batch : {0, 3, 99}) {
        const FlowField gs = FlowPricer::build_batched(g, heur, pos, goal,
                                                       active, /*lambda=*/16,
                                                       batch);
        assert(gs.out == jacobi.out);
    }
    // lambda=0 disables the price, so batching cannot change anything either.
    const FlowField unpriced =
        FlowPricer::build_batched(g, heur, pos, goal, active, 0, 1);
    assert(unpriced.out == jacobi.out);
}

// The payload: a later batch avoids an edge an earlier batch made head-on.
void later_batch_reads_earlier_batch_flow() {
    const Grid g = open5();
    GoalHeuristic heur(g);

    // Agent 0 sits at (1,2) heading West. Agent 1 at (1,1) wants (3,3): East
    // and South descend equally (4 -> 3), and the E,S,W,N scan order makes the
    // unpriced tally pick East -- straight into agent 0.
    const std::vector<Cell> pos = {g.at(1, 2), g.at(1, 1)};
    const std::vector<Cell> goal = {g.at(1, 0), g.at(3, 3)};
    const std::vector<char> active = {1, 1};

    const FlowField jacobi = FlowPricer::build(g, heur, pos, goal, active);
    assert(jacobi.out[slot(g.at(1, 2), 2)] == 1);  // agent 0 -> West
    assert(jacobi.out[slot(g.at(1, 1), 0)] == 1);  // agent 1 -> East (head-on)
    assert(jacobi.out[slot(g.at(1, 1), 1)] == 0);

    // One agent per batch: agent 1 now prices the edge into (1,2) at
    // 3 + 1*1 == 4, which no longer beats standing still (4), while South is
    // still a clean 3. It reroutes.
    const FlowField gs =
        FlowPricer::build_batched(g, heur, pos, goal, active, /*lambda=*/1,
                                  /*batch_size=*/1);
    assert(gs.out[slot(g.at(1, 2), 2)] == 1);  // batch 0 unchanged
    assert(gs.out[slot(g.at(1, 1), 0)] == 0);  // East abandoned
    assert(gs.out[slot(g.at(1, 1), 1)] == 1);  // South taken

    // Deterministic: identical inputs, identical field.
    const FlowField again =
        FlowPricer::build_batched(g, heur, pos, goal, active, 1, 1);
    assert(again.out == gs.out);
}

void parked_agents_are_excluded_and_prewarm_is_neutral() {
    const Grid g = open5();
    const std::vector<Cell> pos = {g.at(2, 0), g.at(2, 4)};
    const std::vector<Cell> goal = {g.at(2, 4), g.at(2, 0)};

    GoalHeuristic a(g);
    const FlowField parked =
        FlowPricer::build_batched(g, a, pos, goal, {1, 0}, 4, 1);
    assert(parked.out[slot(g.at(2, 4), 2)] == 0);
    assert(parked.out[slot(g.at(2, 0), 0)] == 1);

    // Prewarming the base fields (what setup_flow_cycle does before tallying,
    // so a new goal's Dijkstra runs in the fork-join burst rather than inside
    // the agent loop) must not move a single counter.
    GoalHeuristic b(g);
    b.prewarm_targets(goal, {1, 1}, /*threads=*/4, /*oriented=*/false);
    const FlowField warm =
        FlowPricer::build_batched(g, b, pos, goal, {1, 1}, 4, 1);
    GoalHeuristic c(g);
    const FlowField cold =
        FlowPricer::build_batched(g, c, pos, goal, {1, 1}, 4, 1);
    assert(warm.out == cold.out);
}

}  // namespace

int main() {
    one_batch_is_the_one_shot_field();
    later_batch_reads_earlier_batch_flow();
    parked_agents_are_excluded_and_prewarm_is_neutral();
    return 0;
}
