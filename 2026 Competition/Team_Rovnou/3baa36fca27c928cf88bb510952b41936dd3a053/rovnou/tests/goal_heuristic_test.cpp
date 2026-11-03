// rovnou unit test: GoalHeuristic matches an independent BFS on every
// walkable cell, reports kUnreach across a wall partition, and is stable under
// repeated (cached) queries.
#include <cassert>
#include <deque>
#include <vector>

#include "../core/grid.h"
#include "../core/types.h"
#include "../fast/goal_heuristic.h"

using namespace rovnou;

// Independent reference BFS (deliberately not the one under test).
static std::vector<int> ref_bfs(const Grid& g, Cell src) {
    std::vector<int> dist(static_cast<size_t>(g.cells()), -1);
    if (!g.walkable(src)) return dist;
    std::deque<Cell> q;
    dist[static_cast<size_t>(src)] = 0;
    q.push_back(src);
    Cell nb[4];
    while (!q.empty()) {
        const Cell u = q.front();
        q.pop_front();
        const int cnt = g.neighbors(u, nb);
        for (int k = 0; k < cnt; ++k)
            if (dist[static_cast<size_t>(nb[k])] < 0) {
                dist[static_cast<size_t>(nb[k])] =
                    dist[static_cast<size_t>(u)] + 1;
                q.push_back(nb[k]);
            }
    }
    return dist;
}

int main() {
    // 6x6 grid with an interior wall block and a fully-walled-off cell.
    const char* map =
        "type octile\nheight 6\nwidth 6\nmap\n"
        "......\n"
        ".@@@..\n"
        ".@..@.\n"
        ".@..@.\n"
        "....@.\n"
        "......\n";
    Grid g;
    assert(Grid::parse(map, g));

    GoalHeuristic heur(g);

    // Match reference BFS for several goals over every walkable cell.
    const Cell goals[3] = {g.at(0, 0), g.at(2, 3), g.at(5, 5)};
    for (Cell goal : goals) {
        const std::vector<int> ref = ref_bfs(g, goal);
        for (Cell c = 0; c < g.cells(); ++c) {
            const std::int32_t got = heur.distance(c, goal);
            if (!g.walkable(c)) {
                assert(got == GoalHeuristic::kUnreach);
                continue;
            }
            if (ref[static_cast<size_t>(c)] < 0)
                assert(got == GoalHeuristic::kUnreach);
            else
                assert(got == ref[static_cast<size_t>(c)]);
        }
    }

    // Cache identity: repeated field() for the same goal returns the same
    // buffer (one BFS amortised), and distinct goals accumulate.
    const std::int32_t* f1 = heur.field(goals[0]);
    const std::int32_t* f2 = heur.field(goals[0]);
    assert(f1 == f2);
    assert(heur.cached_goals() == 3);
    (void)heur.field(g.at(1, 0));
    assert(heur.cached_goals() == 4);

    // Symmetry sanity: dist(a,b) == dist(b,a) on the undirected grid.
    const Cell a = g.at(0, 5), b = g.at(5, 0);
    assert(heur.distance(a, b) == heur.distance(b, a));

    // O-1a: orientation-true distance counts the unpaid turns that cell-only
    // distance hides. In a 1x3 corridor, starting at the west end and facing
    // east needs two forwards; facing west needs two turns plus two forwards.
    Grid corridor;
    assert(Grid::parse("type o\nheight 1\nwidth 3\nmap\n...\n", corridor));
    GoalHeuristic oriented(corridor);
    assert(oriented.distance(corridor.at(0, 0), corridor.at(0, 2)) == 2);
    assert(oriented.distance_oriented(corridor.at(0, 0), 0,
                                      corridor.at(0, 2)) == 2);
    assert(oriented.distance_oriented(corridor.at(0, 0), 2,
                                      corridor.at(0, 2)) == 4);
    assert(oriented.distance_oriented(corridor.at(0, 1), 0,
                                      corridor.at(0, 2)) == 1);
    assert(oriented.step_cost(corridor.at(0, 0), corridor.at(0, 1)) == 1);

    return 0;
}
