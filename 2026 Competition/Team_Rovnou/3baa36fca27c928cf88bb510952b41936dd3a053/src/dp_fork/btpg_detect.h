// Geometric-BTPG bi-pair DETECTION core (executor-independent, unit-testable).
// Given the agent-level dependency graph and each contending agent's crossing
// motion, decides which crossing passing-orders are SWITCHABLE — i.e. either
// order is (a) geometrically collision-free under the exact swept-box predicate
// AND (b) reversible without creating a wait-cycle (deadlock).
//
// This header holds ONLY the abstract core so it can be tested with mock queues
// and mock motions. The executor glue (build the graph from the live TPG +
// staged_actions, build CrossingRole boxes from get_real_locations, iterate the
// deg-4 crossings, drive promote_visit_to_front per tick) lands in
// default_executor.cpp in the next increment. Std-only + geom_collision.h.
#ifndef DPFORK_BTPG_DETECT_H
#define DPFORK_BTPG_DETECT_H

#include <unordered_map>
#include <vector>

#include "../../inc/geom_collision.h"

namespace DPFork {
namespace BTPG {

// Agent-level dependency graph G. Edge a->b means "b must wait for a": a is ahead
// of b at a shared cell (Type-2, consecutive in a tpg[c] queue) or a precedes b
// on its own path (Type-1). A deadlock is exactly a directed cycle in G. A
// crossing passing-order switch reverses some edges; it is safe only if no
// reversal closes a cycle.
struct DepGraph {
    std::unordered_map<int, std::vector<int>> succ;  // a -> { b : edge a->b }

    void add_edge(int a, int b) { succ[a].push_back(b); }

    // Can `from` reach `to` over directed edges? Bounded DFS. On hitting the
    // depth bound it returns true (CONSERVATIVE: assume reachable => refuse the
    // switch, never grant an unproven-safe one).
    bool reaches(int from, int to, int max_steps = 1 << 20) const {
        if (from == to) return true;
        std::vector<int> stack;
        stack.push_back(from);
        std::unordered_map<int, char> seen;
        seen[from] = 1;
        int steps = 0;
        while (!stack.empty()) {
            if (++steps > max_steps) return true;  // conservative
            const int u = stack.back();
            stack.pop_back();
            auto it = succ.find(u);
            if (it == succ.end()) continue;
            for (const int w : it->second) {
                if (w == to) return true;
                if (!seen[w]) {
                    seen[w] = 1;
                    stack.push_back(w);
                }
            }
        }
        return false;
    }
};

// promote_visit_to_front lifts `promoted` to the FRONT of a crossing queue,
// jumping the head + every intermediate in `jumped`. Each jump reverses edge
// m->promoted into promoted->m. The switch preserves acyclicity IFF NO jumped m
// can already reach `promoted` over the current edge set (incl. switch_edges
// from earlier grants this episode, which the caller must have folded in) —
// otherwise the new promoted->m edge closes a cycle. CONSERVATIVE: refuse on any
// reachable jumped agent.
inline bool reversal_keeps_acyclic(const DepGraph& g, int promoted,
                                   const std::vector<int>& jumped) {
    for (const int m : jumped)
        if (g.reaches(m, promoted)) return false;
    return true;
}

// An agent's two geometric roles at a contested crossing: the box it sweeps when
// it MOVES through the crossing, and the static box it occupies while HELD.
struct CrossingRole {
    Geom::BoxMotion move;
    Geom::BoxMotion held;
};

// Geometric switchability: BOTH orders collision-free — "a moves while b holds"
// AND "b moves while a holds" — so whichever wins FCFS is always safe. Uses the
// exact swept-box predicate (necessary because vertex/edge is insufficient).
inline bool both_orders_clear(const CrossingRole& a, const CrossingRole& b) {
    const bool a_first_ok = !Geom::moving_boxes_collide(a.move, b.held);
    const bool b_first_ok = !Geom::moving_boxes_collide(b.move, a.held);
    return a_first_ok && b_first_ok;
}

// A candidate pair is SWITCHABLE iff both orders are geometrically clear AND the
// reversal preserves acyclicity. Both gates only ever turn a candidate switch
// back into the planned (baseline) order, so a switchable=false pair just keeps
// base TPG behavior — the property that makes the lever no-worse-than-base.
inline bool is_switchable(const CrossingRole& a, const CrossingRole& b,
                          const DepGraph& g, int promoted,
                          const std::vector<int>& jumped) {
    return both_orders_clear(a, b) && reversal_keeps_acyclic(g, promoted, jumped);
}

}  // namespace BTPG
}  // namespace DPFork

#endif  // DPFORK_BTPG_DETECT_H
