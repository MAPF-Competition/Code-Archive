#pragma once
// Minimal deterministic grid simulator for rovnou tests (increment 1:
// unit-speed; 3-tick physics + delay slack arrive with window.h, README 増分 2).
// Asserts the safety invariants every tick: vertex-disjoint next positions and
// no edge swaps — a violating planner step aborts the test run.
#include <cassert>
#include <deque>
#include <vector>

#include "../core/grid.h"
#include "../core/oracle.h"
#include "../core/pibt.h"
#include "../core/types.h"

namespace rovnou {

struct MicroSim {
    const Grid& g;
    const Oracle& oracle;
    std::vector<Cell> pos;                   // per agent
    std::vector<std::deque<Cell>> errands;   // per agent: remaining errands
    std::deque<std::deque<Cell>> task_pool;  // FIFO of errand chains
    std::vector<double> elapsed;             // PIBT priority accumulator
    long long completed_tasks = 0;
    long long completed_errands = 0;
    long long work_limit;

    MicroSim(const Grid& grid, const Oracle& orc, std::vector<Cell> starts,
             std::deque<std::deque<Cell>> pool, long long wl)
        : g(grid), oracle(orc), pos(std::move(starts)),
          errands(pos.size()), task_pool(std::move(pool)),
          elapsed(pos.size(), 0.0), work_limit(wl) {
        for (size_t i = 0; i < pos.size(); ++i) assign_if_free(static_cast<int>(i));
    }

    void assign_if_free(int a) {
        if (errands[static_cast<size_t>(a)].empty() && !task_pool.empty()) {
            errands[static_cast<size_t>(a)] = task_pool.front();
            task_pool.pop_front();
        }
    }

    Cell goal_of(int a) const {
        const auto& e = errands[static_cast<size_t>(a)];
        return e.empty() ? pos[static_cast<size_t>(a)] : e.front();
    }

    void tick() {
        const int n = static_cast<int>(pos.size());
        std::vector<AgentId> order(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i) order[static_cast<size_t>(i)] = i;
        std::stable_sort(order.begin(), order.end(), [&](AgentId a, AgentId b) {
            if (elapsed[static_cast<size_t>(a)] != elapsed[static_cast<size_t>(b)])
                return elapsed[static_cast<size_t>(a)] >
                       elapsed[static_cast<size_t>(b)];
            return a < b;
        });
        auto nb = [&](Cell c, Cell out[4]) { return g.neighbors(c, out); };
        auto h = [&](AgentId a, Cell c) {
            const int d = oracle.dist(c, goal_of(a));
            return d < 0 ? 1 << 20 : d;
        };
        Pibt::Result r =
            Pibt::step(g.cells(), nb, pos, order, h, work_limit);

        // safety invariants (the whole point of the microsim)
        std::vector<AgentId> occ(static_cast<size_t>(g.cells()), kNoAgent);
        for (int i = 0; i < n; ++i) {
            const Cell c = r.next[static_cast<size_t>(i)];
            assert(g.walkable(c));
            assert(occ[static_cast<size_t>(c)] == kNoAgent);  // vertex
            occ[static_cast<size_t>(c)] = i;
        }
        for (int i = 0; i < n; ++i) {  // edge swap
            const Cell to = r.next[static_cast<size_t>(i)];
            const AgentId b = // who was on my target?
                [&] {
                    for (int j = 0; j < n; ++j)
                        if (pos[static_cast<size_t>(j)] == to) return j;
                    return static_cast<int>(kNoAgent);
                }();
            if (b != kNoAgent && b != i)
                assert(r.next[static_cast<size_t>(b)] !=
                       pos[static_cast<size_t>(i)]);
        }

        for (int i = 0; i < n; ++i) {
            pos[static_cast<size_t>(i)] = r.next[static_cast<size_t>(i)];
            auto& e = errands[static_cast<size_t>(i)];
            if (!e.empty() && pos[static_cast<size_t>(i)] == e.front()) {
                e.pop_front();
                ++completed_errands;
                if (e.empty()) { ++completed_tasks; assign_if_free(i); }
            }
            // classic PIBT priority: grows while a goal is pending, resets on
            // completion tickover (kept simple + deterministic).
            elapsed[static_cast<size_t>(i)] =
                e.empty() ? 0.0 : elapsed[static_cast<size_t>(i)] + 1.0;
        }
    }
};

}  // namespace rovnou
