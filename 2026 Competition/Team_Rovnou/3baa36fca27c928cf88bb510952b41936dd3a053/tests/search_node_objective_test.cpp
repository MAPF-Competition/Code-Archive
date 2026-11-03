// Characterization test for the GUIDE-PATH A* objective ordering.
//
// The guide-path A* (DPFork::astar, src/dp_fork/search.cpp) ranks open-list
// nodes with `cmp_less_of` and screens re-expansions with `re_of`, both defined
// in default_planner/search_node.h. Their shared sort key IS the path-selection
// objective every guide path is chosen by:
//
//     key(node) = op_flow + all_vertex_flow + (g + h)
//
// This test PINS that exact ordering so any alternative objective has a precise
// baseline to be compared against. It is a characterization test of existing,
// unchanged behavior — it must pass against HEAD. The RED/GREEN cycle begins
// only when a NEW objective is introduced and tested for "prefers a better path".
//
// Build (mirrors Makefile test-standalone pattern):
//   g++ -std=c++17 -O2 -I default_planner tests/search_node_objective_test.cpp -o /tmp/sno && /tmp/sno

#include "search_node.h"

#include <cstdio>

using DefaultPlanner::s_node;
using DefaultPlanner::re_of;
using DefaultPlanner::cmp_less_of;

static int g_failed = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        if (!(cond)) {                                                       \
            std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__,     \
                         #cond);                                             \
            ++g_failed;                                                      \
        }                                                                    \
    } while (0)

// Build an s_node carrying only the fields the objective key reads.
static s_node mk(int g, int h, int op_flow, int all_vertex_flow,
                 double tie = 0.0) {
    s_node n;
    n.g = g;
    n.h = h;
    n.op_flow = op_flow;
    n.all_vertex_flow = all_vertex_flow;
    n.tie_breaker = tie;
    return n;
}

static int key(const s_node& n) {
    return n.get_op_flow() + n.get_all_vertex_flow() + n.get_f();
}

int main() {
    const re_of re;
    const cmp_less_of less;

    // ---- 1. The objective key is exactly op_flow + all_vertex_flow + g + h ----
    {
        s_node n = mk(/*g=*/5, /*h=*/5, /*op_flow=*/3, /*all_vertex_flow=*/2);
        CHECK(n.get_f() == 10);   // g + h
        CHECK(key(n) == 15);      // 3 + 2 + 10
    }

    // ---- 2. re_of: lower composite key strictly dominates (lower contra-flow wins) ----
    {
        s_node a = mk(5, 5, 0, 0);   // key 10, zero flow
        s_node b = mk(5, 5, 3, 0);   // key 13, +3 op_flow
        CHECK(re(a, b) == true);     // a (cheaper) precedes b
        CHECK(re(b, a) == false);
    }

    // ---- 3. Length and flow are weighted 1:1 in the key (a plain sum) ----
    // A longer pure path (g+3) ties a shorter path that pays +3 op_flow.
    {
        s_node longer = mk(8, 5, 0, 0);   // key 13 (g=8, no flow)
        s_node flowed = mk(5, 5, 3, 0);   // key 13 (g=5, +3 flow)
        CHECK(key(longer) == key(flowed));
        CHECK(re(longer, flowed) == false);   // neither dominates: equal objective
        CHECK(re(flowed, longer) == false);
    }

    // ---- 4. all_vertex_flow enters the key identically to op_flow ----
    {
        s_node by_op  = mk(5, 5, 3, 0);   // +3 via op_flow
        s_node by_vtx = mk(5, 5, 0, 3);   // +3 via all_vertex_flow
        CHECK(key(by_op) == key(by_vtx));
        CHECK(re(by_op, by_vtx) == false);
        CHECK(re(by_vtx, by_op) == false);
    }

    // ---- 5. cmp_less_of agrees with re_of on distinct composite keys ----
    {
        s_node a = mk(5, 5, 0, 0);   // key 10
        s_node b = mk(5, 5, 3, 0);   // key 13
        CHECK(less(a, b) == true);
        CHECK(less(b, a) == false);
    }

    // ---- 6. Tie chain L1: equal composite key, lower f wins ----
    {
        s_node lo_f = mk(2, 6, 5, 0);   // f=8,  key=13
        s_node hi_f = mk(5, 5, 3, 0);   // f=10, key=13
        CHECK(key(lo_f) == key(hi_f));
        CHECK(less(lo_f, hi_f) == true);    // among equal objective, prefer lower f
        CHECK(less(hi_f, lo_f) == false);
    }

    // ---- 7. Tie chain L2: equal composite + equal f, HIGHER g wins (deeper node first) ----
    {
        s_node hi_g = mk(6, 4, 3, 0);   // f=10, key=13, g=6
        s_node lo_g = mk(4, 6, 3, 0);   // f=10, key=13, g=4
        CHECK(hi_g.get_f() == lo_g.get_f());
        CHECK(less(hi_g, lo_g) == true);    // g preference is DESCENDING
        CHECK(less(lo_g, hi_g) == false);
    }

    // ---- 8. Tie chain L3: equal composite + f + g, lower tie_breaker wins (ascending) ----
    {
        s_node lo_t = mk(5, 5, 3, 0, /*tie=*/0.2);
        s_node hi_t = mk(5, 5, 3, 0, /*tie=*/0.7);
        CHECK(less(lo_t, hi_t) == true);
        CHECK(less(hi_t, lo_t) == false);
    }

    // ---- 9. re_of is composite-key ONLY: equal key but different f is a TIE for re_of ----
    // (distinguishes the dominance rule from the open-order: re_of ignores the f/g
    //  refinement that cmp_less_of applies, so neither node dominates the other.)
    {
        s_node lo_f = mk(2, 6, 5, 0);   // f=8,  key=13
        s_node hi_f = mk(5, 5, 3, 0);   // f=10, key=13
        CHECK(re(lo_f, hi_f) == false);
        CHECK(re(hi_f, lo_f) == false);
    }

    if (g_failed == 0) {
        std::printf("search_node_objective: all checks passed "
                    "(key = op_flow + all_vertex_flow + g + h)\n");
        return 0;
    }
    std::fprintf(stderr, "search_node_objective: %d check(s) FAILED\n", g_failed);
    return 1;
}
