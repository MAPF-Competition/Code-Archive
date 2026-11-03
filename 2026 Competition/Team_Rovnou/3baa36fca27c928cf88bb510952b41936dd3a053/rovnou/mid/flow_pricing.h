#pragma once
// Live counter-flow pricing (mechanism-2 port of dp_fork's FW op_flow).
//
// The measured OPEN-map gap (random 74%) is dominated by dp_fork's live flow
// pricing: op_flow = (out+1)*in explodes on counter-flow edges and reprices the
// fleet each cycle so agents spread and avoid head-on (NOPRICE = -24.8%,
// project_rovnou_gap_rootcause). rovnou routes each agent on its solo shortest
// path, blind to the rest of the fleet.
//
// Each plan call, every active agent's INTENDED step (the neighbour that most
// cuts its goal distance) is tallied per directed edge. The distance field then
// pays a per-edge penalty for stepping INTO an edge whose head cell has agents
// heading back the other way (counter-flow), so the whole route -- not one step
// -- steers around head-on congestion.
//
// SWEEP ORDER (C-1b-GS). Tallying every agent against the same empty field is a
// JACOBI sweep: nobody sees anybody. On an open map that is harmless, but on a
// corridor map the whole fleet reroutes around a jam none of them has entered,
// arrives together on the alternative, and the cycle repeats -- warehouse
// completed nothing for its first 600 ticks. dp_fork's Frank-Wolfe is
// Gauss-Seidel: it applies flow as it goes. `build_batched` does the same, in
// deterministic batches of agent ids: batch k prices against the flow batches
// 0..k-1 deposited. Batch size 1 is pure Gauss-Seidel; a single batch is
// exactly the Jacobi sweep, because an empty field prices nothing -- which is
// why `build()` is just this function with one batch and no price.
//
// The tally reads distances only; the caller (setup_flow_cycle) prewarms the
// base fields first, so an agent loop never triggers a Dijkstra. Determinism:
// agents are visited in id order and a batch's tallies land after all of its
// intents are decided, so nothing inside a batch can observe its own siblings.
#include <algorithm>
#include <cstdint>
#include <vector>

#include "../core/grid.h"
#include "../core/types.h"
#include "../fast/goal_heuristic.h"
#include "flow_field.h"

namespace rovnou {

class FlowPricer {
  public:
    static int dir_between(const Grid& g, Cell u, Cell v) {
        const int cols = g.cols;
        const int dr = v / cols - u / cols;
        const int dc = v % cols - u % cols;
        if (dr == 0 && dc == 1) return 0;
        if (dr == 1 && dc == 0) return 1;
        if (dr == 0 && dc == -1) return 2;
        if (dr == -1 && dc == 0) return 3;
        return -1;
    }

    // Tally each active agent's intended step (steepest goal-distance descent),
    // one deterministic batch at a time. Within a batch every intent is decided
    // against the flow standing at the batch's start; the tallies land only when
    // the batch closes.
    //
    // `batch_size` <= 0 (or >= N) is a single batch == the Jacobi sweep.
    static FlowField build_batched(const Grid& grid, GoalHeuristic& heur,
                                   const std::vector<Cell>& pos,
                                   const std::vector<Cell>& goal,
                                   const std::vector<char>& active,
                                   int lambda, int batch_size) {
        FlowField f;
        f.out.assign(static_cast<size_t>(grid.cells()) * 4, 0);
        const int n = static_cast<int>(pos.size());
        if (n == 0) return f;
        const int width =
            (batch_size <= 0 || batch_size > n) ? n : batch_size;
        const int price = std::max(0, lambda);

        std::vector<int> intent(static_cast<size_t>(n), -1);
        Cell nb[4];
        for (int start = 0; start < n; start += width) {
            const int stop = std::min(n, start + width);
            for (int a = start; a < stop; ++a) {
                const size_t ai = static_cast<size_t>(a);
                if (!active[ai]) continue;
                const Cell cur = pos[ai];
                const Cell g = goal[ai];
                // Standing still is never priced: a counter-flow toll must be
                // able to reroute an agent, not to talk it into waiting.
                std::int32_t best = heur.distance(cur, g);
                int best_dir = -1;
                const int cnt = grid.neighbors(cur, nb);
                for (int k = 0; k < cnt; ++k) {
                    const int dir = dir_between(grid, cur, nb[k]);
                    if (dir < 0) continue;
                    const std::int32_t dn =
                        heur.distance(nb[k], g) +
                        static_cast<std::int32_t>(price) * f.counter(nb[k], dir);
                    if (dn < best) {
                        best = dn;
                        best_dir = dir;
                    }
                }
                intent[ai] = best_dir;
            }
            for (int a = start; a < stop; ++a) {
                const size_t ai = static_cast<size_t>(a);
                if (intent[ai] < 0) continue;
                const size_t idx = (static_cast<size_t>(pos[ai]) << 2) |
                                   static_cast<size_t>(intent[ai]);
                if (f.out[idx] < 65535) ++f.out[idx];
            }
        }
        return f;
    }

    // The historical one-shot sweep: one batch, no price. Byte-identical to the
    // pre-C-1b field (pinned by flow_batch_test).
    static FlowField build(const Grid& grid, GoalHeuristic& heur,
                           const std::vector<Cell>& pos,
                           const std::vector<Cell>& goal,
                           const std::vector<char>& active) {
        return build_batched(grid, heur, pos, goal, active, /*lambda=*/0,
                             /*batch_size=*/0);
    }
};

}  // namespace rovnou
